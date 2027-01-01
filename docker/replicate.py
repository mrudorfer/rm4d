"""Drivers around the unchanged rm4d classes: maps, IK ground truth and the base position example."""
import argparse
import json
import os
import pathlib
import sys
import time
import types

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'experiment_scripts'))

from rm4d import HitStats, JointSpaceConstructor, ReachabilityMap4D, Zacharias5DMap, ZachariasMap  # noqa: E402
from rm4d.base_pos_grid import BasePosGrid  # noqa: E402
from rm4d.rmap import MapBase  # noqa: E402
from rm4d.robots import Franka, Simulator, UR5E  # noqa: E402
from eval_poses import get_evaluation_poses  # noqa: E402
from exp_utils import franka_versions  # noqa: E402

KINDS = {'rm4d': ReachabilityMap4D, 'za5d': Zacharias5DMap, 'zach': ZachariasMap}


class SharedMaps(MapBase):
    """Hands every sampled pose to several of the authors' maps."""

    def __init__(self, maps, keep=0):
        self.maps, self.keep, self.poses = maps, keep, []

    def get_indices_for_ee_pose(self, tf_ee):
        if len(self.poses) < self.keep:
            self.poses.append(tf_ee)
        return [m.get_indices_for_ee_pose(tf_ee) for m in self.maps.values()]

    @property
    def shape(self):
        return [m.shape for m in self.maps.values()]

    def mark_reachable(self, map_indices):
        for m, idx in zip(self.maps.values(), map_indices):
            m.mark_reachable(idx)

    def is_reachable(self, map_indices):
        return [m.is_reachable(idx) for m, idx in zip(self.maps.values(), map_indices)]


class SharedStats:
    def __init__(self, stats):
        self.stats = stats

    def record_access(self, indices):
        for s, idx in zip(self.stats.values(), indices):
            s.record_access(idx)


class FastCollision:
    """Same collision answer as upstream, found sooner.

    Upstream asks for all points closer than 100 mm and then keeps penetrations over 1 mm; between two links, asking for
    0 mm is enough. The ground check keeps 100 mm: with 0 mm Bullet finds a few contacts (4 of 60,000) that upstream misses.
    The pair that collided last is tried first. Link pairs are those of in_self_collision in franka.py and ur5e.py.
    """
    _pairs = None

    def _hit(self, a, b):
        if a is None:
            points = self.sim.bullet_client.getClosestPoints(self.robot_id, self.sim.plane_id, 0.1)
        else:
            points = self.sim.bullet_client.getClosestPoints(self.robot_id, self.robot_id, 0.0, linkIndexA=a, linkIndexB=b)
        return any(p[8] < -0.001 for p in points)

    def in_collision(self):
        if self._pairs is None:
            first, skip = (6, (7, 11)) if isinstance(self, Franka) else (5, (11, 16, 17))
            self._pairs = [(None, None)] + [(a, b) for a in range(first)
                                            for b in range(a + 2, self.end_effector_link_id + 1) if b not in skip]
        for i, pair in enumerate(self._pairs):
            if self._hit(*pair):
                self._pairs.insert(0, self._pairs.pop(i))
                return True
        return False


def make_robot(name, degrees=166, mixins=()):
    sim = Simulator(with_gui=False)
    base = Franka if name == 'franka' else UR5E
    cls = type('Robot', (*mixins, base), {}) if mixins else base
    return cls(sim, urdf_fn=franka_versions[degrees]) if name == 'franka' else cls(sim)


def build_maps(robot_name, until, every, out, kinds=('rm4d', 'za5d', 'zach'), max_minutes=50.0, keep=0, seed=42):
    """Fill the maps from one sequence of configurations; continues from the last checkpoint in `out`."""
    out = pathlib.Path(out)
    robot = make_robot(robot_name, mixins=(FastCollision,))
    record = 1_000_000 if every == 500_000 else every
    limits = {'xy_limits': [-robot.range_radius, robot.range_radius], 'z_limits': [0, robot.range_z], 'voxel_res': 0.05}
    dirs = {k: out / f'{k}_{robot_name}_joint_{seed}' for k in kinds}
    state_file = out / f'state_{robot_name}.json'
    maps = {k: KINDS[k](**limits) for k in kinds}
    stats = {k: HitStats(m.shape, record_every=record) for k, m in maps.items()}
    done, spent, rng_state = 0, 0.0, None
    if state_file.exists():
        state = json.loads(state_file.read_text())
        done, spent, rng_state = state['done'], state['seconds'], state['rng']
        for k in kinds:
            if k == 'zach':  # the in-plane reference axes are random, so they are kept with the map
                saved = np.load(out / f'zach_{robot_name}_last.npz')
                maps[k].sphere_point_tfs = saved['tfs']
                maps[k].map = np.unpackbits(saved['bits'], count=maps[k].map.size).reshape(maps[k].shape).astype(bool)
            else:
                maps[k] = KINDS[k].from_file(dirs[k] / str(done) / 'rmap.npy')
            stats[k]._hit_map = maps[k].map.copy()
            stats[k]._access_count = done
            access, hits = np.load(dirs[k] / 'hit_stats.npy')
            stats[k].access_values, stats[k].hit_values = access.astype(int).tolist(), hits.astype(int).tolist()
            stats[k]._hit_count = int(maps[k].map.sum())
    shared = SharedMaps(maps, keep=keep if done == 0 else 0)
    constructor = JointSpaceConstructor(shared, robot, seed=seed)
    if rng_state:
        constructor.rng.bit_generator.state = rng_state
    begin = time.time()
    while done < until:
        t0 = time.time()
        constructor.sample(n_samples=every, prevent_collisions=True, hit_stats=SharedStats(stats))
        step = time.time() - t0
        done, spent = done + every, spent + step
        for k, m in maps.items():
            dirs[k].mkdir(parents=True, exist_ok=True)
            stats[k].to_file(str(dirs[k]))
            if k == 'zach':
                bits = np.packbits(m.map)
                np.savez(out / f'zach_{robot_name}_last.npz', tfs=m.sphere_point_tfs, bits=bits)
                np.savez(dirs[k] / f'{done}.npz', bits=bits)
            else:
                (dirs[k] / str(done)).mkdir(exist_ok=True)
                m.to_file(str(dirs[k] / str(done) / 'rmap.npy'))
        if shared.poses and len(shared.poses) >= shared.keep:
            np.save(out / f'first_poses_{robot_name}.npy', np.array(shared.poses))
            shared.poses, shared.keep = [], 0
        state_file.write_text(json.dumps(
            {'done': done, 'seconds': spent, 'rng': constructor.rng.bit_generator.state}))
        print(f'[maps] {robot_name} {done} samples, {spent:.0f} s, {every / step:.0f} samples/s, load {os.getloadavg()}, '
              f'cells { {k: s._hit_count for k, s in stats.items()} }', flush=True)
        if time.time() - begin + 1.1 * step > 60 * max_minutes:
            break
    robot.sim.disconnect()
    return maps


class CachedConfigs:
    """Upstream reseeds the generator for every pose, so each pose gets the same 200 random configurations.

    They are drawn once here instead of once per pose. The solutions are the same (tested in demo.py).
    """
    _configs, _next = None, 0

    def inverse_kinematics(self, pos, quat, threshold=25.0, trials=100, seed=None):
        if self._configs is None:
            rng = np.random.default_rng(seed)
            draw = super().get_random_joint_config
            self._configs = [draw(prevent_collisions=bool(i % 2), rng=rng) for i in range(2 * trials)]
        self._next = 0
        return super().inverse_kinematics(pos, quat, threshold=threshold, trials=trials, seed=seed)

    def get_random_joint_config(self, prevent_collisions=True, rng=None):
        if self._configs is None:
            return super().get_random_joint_config(prevent_collisions=prevent_collisions, rng=rng)
        self._next += 1
        return self._configs[self._next - 1]


class StrictLimits:
    """Also rejects IK results outside the joint limits, which upstream does not check."""

    def in_collision(self):
        q, lim = self.joint_pos(), self.joint_limits
        return bool(np.any(q < lim[:, 0] - 1e-3) or np.any(q > lim[:, 1] + 1e-3)) or super().in_collision()


def solve_ik(robot, tfs, seed=27):
    """Same call as upstream evaluate_ik, but keeps the solution (NaN if there is none)."""
    out = np.full((len(tfs), len(robot.arm_joint_ids)), np.nan)
    for i, tf in enumerate(tfs):
        q = robot.inverse_kinematics(*robot.sim.tf_to_pos_quat(tf), threshold=25, trials=100, seed=seed)
        if q is not None:
            out[i] = q
    return out


def ground_truth(robot_name, degrees, n, start, stop, out, max_minutes=50.0):
    """IK solutions for poses start..stop of the upstream pose set of size n; then a second pass with strict limits."""
    out = pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    robot = make_robot(robot_name, degrees, (CachedConfigs, FastCollision))
    strict = make_robot(robot_name, degrees, (StrictLimits, CachedConfigs, FastCollision))
    poses = get_evaluation_poses(robot.range_radius, robot.range_z, n, 27)
    begin = time.time()
    for a in range(start, stop, 500):
        b = min(a + 500, stop)
        name = out / f'ik_{robot_name}{degrees}_n{n}_{a:07d}.npz'
        if name.exists():
            continue
        if time.time() - begin > 60 * max_minutes:
            print('[ik] time limit, stopping', flush=True)
            break
        t0 = time.time()
        q = solve_ik(robot, poses[a:b])
        t1 = time.time()
        lim = robot.joint_limits
        with np.errstate(invalid='ignore'):
            outside = np.any((q < lim[:, 0] - 1e-3) | (q > lim[:, 1] + 1e-3), axis=1)
        q_strict = q.copy()
        q_strict[outside] = solve_ik(strict, poses[a:b][outside])
        np.savez(name, q=q, q_strict=q_strict)
        print(f'[ik] {robot_name}{degrees} {a}-{b}: {(b - a) / (t1 - t0):.1f} poses/s, second pass {time.time() - t1:.0f} s, '
              f'reachable {np.mean(~np.isnan(q[:, 0])):.3f}, outside limits {outside.sum()}, '
              f'strict {np.mean(~np.isnan(q_strict[:, 0])):.3f}, load {os.getloadavg()[0]:.1f}', flush=True)


def base_position(rmap):
    """find_base_position_example.py without the GUI. BURG Toolkit is only used there to read and show the scene."""
    burg = types.ModuleType('burg_toolkit')
    sys.modules.setdefault('burg_toolkit', burg)
    import find_base_position_example as example
    example.scene_dir = str(pathlib.Path(example.__file__).parent / 'assets' / 'scene01')
    grasps = example.load_grasps()
    t0 = time.perf_counter()
    grids = []
    for poses in grasps.values():
        grid = BasePosGrid(x_limits=[0, 2], y_limits=[0, 2], n_bins_x=int(2 / 0.05), n_bins_y=int(2 / 0.05))
        for g in poses:
            grid.add_base_positions(rmap.get_base_positions(g))
        grids.append(grid)
    for other in grids[1:]:
        grids[0].intersect(other)
    inverse_s = time.perf_counter() - t0
    x, y = grids[0].get_best_pos()
    robot = make_robot('franka')
    result = {'grasps': sum(len(g) for g in grasps.values()), 'inverse_s': inverse_s, 'best': [x, y],
              'best_value': float(grids[0].grid.max()), 'cells': int(np.count_nonzero(grids[0].grid)), 'objects': {}}
    forward_s = 0.0
    for name, poses in grasps.items():
        poses[:, 0, 3] -= x
        poses[:, 1, 3] -= y
        t0 = time.perf_counter()
        pred = np.array([rmap.is_reachable(rmap.get_indices_for_ee_pose(g)) for g in poses])
        forward_s += time.perf_counter() - t0
        truth = ~np.isnan(solve_ik(robot, poses, seed=0)[:, 0])
        result['objects'][name] = {'map': int(pred.sum()), 'ik': int(truth.sum()), 'agree': int((pred == truth).sum())}
    result['forward_s'] = forward_s
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('what', choices=['maps', 'ik', 'base'])
    parser.add_argument('--robot', choices=['franka', 'ur5e'], default='franka')
    parser.add_argument('--degrees', type=int, choices=list(franka_versions), default=166)
    parser.add_argument('--until', type=int, default=10_000_000)
    parser.add_argument('--every', type=int, default=1_000_000)
    parser.add_argument('--keep', type=int, default=0, help='save the first poses, for the independent check')
    parser.add_argument('--kinds', nargs='+', choices=list(KINDS), default=list(KINDS))
    parser.add_argument('--n', type=int, default=100_000, help='size of the pose set')
    parser.add_argument('--start', type=int, default=0)
    parser.add_argument('--stop', type=int)
    parser.add_argument('--max-minutes', type=float, default=50.0)
    parser.add_argument('--map', help='rmap.npy for `base`')
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    if args.what == 'maps':
        build_maps(args.robot, args.until, args.every, args.out, args.kinds, max_minutes=args.max_minutes, keep=args.keep)
    elif args.what == 'ik':
        ground_truth(args.robot, args.degrees, args.n, args.start, args.stop or args.n, args.out, args.max_minutes)
    else:
        result = base_position(ReachabilityMap4D.from_file(args.map))
        print(json.dumps(result, indent=1))
        (pathlib.Path(args.out) / 'base_position.json').write_text(json.dumps(result, indent=1))


if __name__ == '__main__':
    main()
