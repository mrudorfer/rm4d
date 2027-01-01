"""Tables from the saved maps and IK solutions: upstream calculate_accuracy.py and our own computation side by side."""
import json
import pathlib
import shutil
import subprocess
import sys

import numpy as np

import independent as own
import replicate as rep
from eval_poses import get_evaluation_poses

INDEX = {'rm4d': own.rm4d_indices, 'za5d': own.za5d_indices}
TOL = 1e-3


def load_ik(folder, tag, n):
    parts = [np.load(f) for f in sorted(folder.glob(f'ik_{tag}_n{n}_*.npz'))]
    return np.concatenate([p['q'] for p in parts]), np.concatenate([p['q_strict'] for p in parts])


def main():
    out, n = pathlib.Path(sys.argv[1]), int(sys.argv[2])
    report = {}
    for name, versions in (('ur5e', [166]), ('franka', [166, 180, 160, 150])):
        robot = rep.make_robot(name)
        size = (robot.range_radius, robot.range_z)
        poses = get_evaluation_poses(*size, n, 27)
        tip = robot.sim.bullet_client.getJointInfo(robot.robot_id, robot.end_effector_link_id)[1].decode()
        for kind in INDEX:
            hits = np.load(out / f'{kind}_{name}_joint_42/hit_stats.npy')[1]
            print(f'\n{name} {kind} new cells per 1M samples: {np.diff(hits, prepend=0).astype(int).tolist()}')
        zach = np.load(out / f'zach_{name}_joint_42/hit_stats.npy')[1]
        print(f'{name} zach new cells per 1M samples: {np.diff(zach, prepend=0).astype(int).tolist()}')
        bits = np.load(out / f'zach_{name}_last.npz')['bits']
        turns = np.unpackbits(bits).reshape(-1, 12).sum(axis=0)
        print(f'{name} zach filled cells per in-plane bin 0..11: {turns.tolist()}')

        tfs = np.load(out / f'first_poses_{name}.npy')
        for kind, index in INDEX.items():
            grid = np.load(out / f'{kind}_{name}_joint_42/{len(tfs)}/rmap.npy', allow_pickle=True).item()['map']
            idx, inside = index(tfs, *size)
            mine = np.zeros_like(grid)
            mine[tuple(idx[inside].T)] = True
            print(f'{name} {kind} own map from {len(tfs)} poses: {int(np.sum(mine != grid))} of {int(grid.sum())} cells differ, '
                  f'{int((~inside).sum())} poses outside')

        for deg in versions:
            tag = f'{name}{deg}'
            urdf = rep.franka_versions[deg] if name == 'franka' else \
                pathlib.Path(rep.franka_versions[166]).parents[1] / 'ur5e_2f85.urdf'
            limits = rep.make_robot(name, deg).joint_limits
            q, q_strict = load_ik(out, tag, n)
            truth = ~np.isnan(q[:, 0])
            arm = own.UrdfArm(urdf, tip)
            err = np.array([sum(own.pose_error(arm.fk(c), tf)) for c, tf in zip(q[truth], poses[truth])])
            over = np.maximum(limits[:, 0] - q[truth], q[truth] - limits[:, 1])
            wrapped = np.mod(q[truth] - limits[:, 0] + TOL, 2 * np.pi) + limits[:, 0] - TOL
            legal = np.all(over <= TOL, axis=1)
            legal_wrapped = np.all(wrapped <= limits[:, 1] + TOL, axis=1)
            strict = ~np.isnan(q_strict[:, 0])
            strict[np.flatnonzero(truth)[legal_wrapped]] = True
            print(f'\n== {tag}: {len(q)} poses, reachable {100 * truth.mean():.2f} %; own FK confirms pose for '
                  f'{np.sum(err <= 25.05)} of {truth.sum()} (max {err.max():.2f}); joints inside limits {legal.sum()} '
                  f'({100 * legal.mean():.1f} %), inside after whole turns {legal_wrapped.sum()}; pose and limits ok '
                  f'{100 * np.mean(legal & (err <= 25.05)):.2f} %')
            print(f'   solutions over the limit per joint: {(over > TOL).sum(axis=0).tolist()}, median excess of those '
                  f'{np.degrees(np.median(over.max(axis=1)[~legal])) if (~legal).any() else 0:.1f} deg, '
                  f'{np.sum(over.max(axis=1) > np.radians(1))} by more than 1 deg, {np.sum(over.max(axis=1) > np.radians(5))} by more '
                  f'than 5 deg; reachable with the limits enforced {100 * strict.mean():.2f} %')

            eval_dir = out / f'eval_{tag}'
            eval_dir.mkdir(exist_ok=True)
            np.save(eval_dir / 'poses.npy', poses[:len(q)])
            np.save(eval_dir / 'reachable_by_ik.npy', truth)
            for kind, index in INDEX.items():
                exp = out / f'{kind}_{name}_joint_42'
                if deg != 166:
                    if kind != 'rm4d':
                        continue
                    exp = shutil.copytree(exp, out / f'{kind}_{tag}_joint_42', dirs_exist_ok=True)
                subprocess.run([sys.executable, 'experiment_scripts/calculate_accuracy.py', str(exp), str(eval_dir)],
                               check=True, capture_output=True)
                theirs = np.load(exp / 'accuracy_metrics.npy')
                idx, inside = index(poses[:len(q)], *size)
                rows, diff = [], 0.0
                print(f'{tag} {kind}: samples | upstream labels acc TPR FPR | limits enforced acc TPR FPR')
                for col in theirs.T:
                    grid = np.load(exp / str(int(col[0])) / 'rmap.npy', allow_pickle=True).item()['map']
                    pred = own.predict(grid, idx, inside)
                    a, b = own.rates(truth, pred), own.rates(strict, pred)
                    diff = max(diff, *np.abs(np.array(a) - 100 * col[[1, 3, 4]]))
                    rows.append([int(col[0]), *a, *b])
                    print(f'  {col[0] / 1e6:4.1f}M | ' + ' '.join(f'{v:6.2f}' for v in a) + ' | '
                          + ' '.join(f'{v:6.2f}' for v in b))
                print(f'  largest difference between upstream calculate_accuracy.py and own rates: {diff:.6f} points')
                report[f'{tag}_{kind}'] = rows
    (out / 'report.json').write_text(json.dumps(report))


if __name__ == '__main__':
    main()
