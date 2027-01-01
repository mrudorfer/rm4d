"""Demo: a small RM4D and 5D map, a small IK ground truth and the base position example, with own checks."""
import os
import pathlib
import subprocess
import sys
import tempfile
import time

import numpy as np

import independent as own
import replicate as rep
from eval_poses import evaluate_ik, get_evaluation_poses

SAMPLES = int(os.environ.get('DEMO_SAMPLES', '100000'))
POSES = int(os.environ.get('DEMO_POSES', '400'))


def main():
    checks = []

    def check(name, ok, text):
        checks.append(ok)
        print(f'[demo] {"PASS" if ok else "FAIL"} {name}: {text}', flush=True)

    out = pathlib.Path(os.environ.get('DEMO_OUT') or tempfile.mkdtemp())
    t0 = time.time()
    maps = rep.build_maps('franka', SAMPLES, SAMPLES, out, keep=SAMPLES)
    sizes = [maps[k].map.size for k in ('zach', 'za5d', 'rm4d')]
    check('Table II', sizes == [114307200, 9525600, 1714608], f'cells {sizes}')
    print(f'[demo] {SAMPLES} samples in {time.time() - t0:.0f} s')

    n_up = SAMPLES // 5
    subprocess.run([sys.executable, str(pathlib.Path(rep.__file__).parents[1] / 'experiment_scripts/create_map.py'),
                    '-r', 'franka', '-n', str(n_up), '-e', str(n_up)], cwd=out, check=True, capture_output=True)
    upstream = np.load(out / f'data/rm4d_franka_joint_42/{n_up}/rmap.npy', allow_pickle=True).item()['map']
    tfs = np.load(out / 'first_poses_franka.npy')
    for name, index, n, grid in (('rm4d', own.rm4d_indices, SAMPLES, maps['rm4d'].map),
                                 ('5D', own.za5d_indices, SAMPLES, maps['za5d'].map),
                                 ('upstream create_map.py', own.rm4d_indices, n_up, upstream)):
        idx, inside = index(tfs[:n], 1.05, 1.35)
        mine = np.zeros_like(grid)
        mine[tuple(idx[inside].T)] = True
        diff = int(np.sum(mine != grid))
        check(f'own index, {name}', diff <= 2, f'{diff} of {int(grid.sum())} filled cells differ, '
              f'{int((~inside).sum())} poses outside')

    poses = get_evaluation_poses(1.05, 1.35, POSES, 27)
    fast = rep.make_robot('franka', mixins=(rep.CachedConfigs, rep.FastCollision))
    plain = rep.make_robot('franka')
    t0 = time.time()
    q = rep.solve_ik(fast, poses)
    t1 = time.time()
    truth = ~np.isnan(q[:, 0])
    n_same = min(100, POSES)
    same = evaluate_ik(poses[:n_same], plain.sim, plain, 25, 100, 27)
    t2 = time.time()
    check('IK shortcut', bool(np.all(same == truth[:n_same])),
          f'{int(np.sum(same == truth[:n_same]))} of {n_same} labels equal to upstream evaluate_ik '
          f'({POSES / (t1 - t0):.1f} against {n_same / (t2 - t1):.1f} poses/s)')

    tip = fast.sim.bullet_client.getJointInfo(fast.robot_id, fast.end_effector_link_id)[1].decode()
    arm = own.UrdfArm(rep.franka_versions[166], tip)
    rng = np.random.default_rng(1)
    worst = np.max([own.pose_error(arm.fk(c), fast.sim.pos_quat_to_tf(*fast.forward_kinematics(c)))
                    for c in (fast.joint_limits[:, 0] + rng.random((200, 7)) * np.ptp(fast.joint_limits, axis=1))], axis=0)
    check('own forward kinematics', bool(worst[0] < 0.1 and worst[1] < 0.1), f'worst {worst[0]:.5f} mm, {worst[1]:.5f} deg')
    good = [sum(own.pose_error(arm.fk(c), tf)) <= 25.1 for c, tf in zip(q[truth], poses[truth])]
    outside = np.any((q[truth] < fast.joint_limits[:, 0] - 1e-3) | (q[truth] > fast.joint_limits[:, 1] + 1e-3), axis=1)
    check('IK labels', bool(np.all(good)), f'{sum(good)} of {len(good)} reachable poses confirmed')
    print(f'[demo] note: {int(outside.sum())} of {len(outside)} IK solutions are outside the joint limits (not checked upstream)')
    for name, index in (('rm4d', own.rm4d_indices), ('za5d', own.za5d_indices)):
        acc, tpr, fpr = own.rates(truth, own.predict(maps[name].map, *index(poses, 1.05, 1.35)))
        print(f'[demo] {name} after only {SAMPLES} samples: accuracy {acc:.1f} %, TPR {tpr:.1f} %, FPR {fpr:.1f} % '
              '(the paper uses at least 1M samples)')
    base = rep.base_position(maps['rm4d'])
    check('base position', base['grasps'] == 800 and base['cells'] > 0,
          f'{base["grasps"]} grasps, best {np.round(base["best"], 3)}, grid {base["inverse_s"]:.2f} s, '
          f'forward {base["forward_s"]:.3f} s')
    print(f'[demo] RESULT: {"PASS" if all(checks) else "FAIL"} ({sum(checks)}/{len(checks)})')
    return 0 if all(checks) else 1


if __name__ == '__main__':
    sys.exit(main())
