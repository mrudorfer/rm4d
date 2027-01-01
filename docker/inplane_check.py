"""In-plane rotation index of ZachariasMap (the 6D map): a small test, and its effect on the accuracy.

`signed_index` is the correction of docker/inplane_angle.patch. No file of rm4d is changed.

  python docker/inplane_check.py                     the test only
  python docker/inplane_check.py /out franka 20000   also both 6D maps from the saved poses of `replicate.py maps --keep`,
                                                     with the IK solutions of `replicate.py ik --n 20000` as ground truth
"""
import pathlib
import sys

import numpy as np

import independent as own
import replicate as rep
from rm4d import ZachariasMap

N_BINS = 12


def signed_index(sphere_map, tf_ee, sphere_point_idx):
    rot = sphere_map.sphere_point_tfs[sphere_point_idx][:3, :3]
    beta = np.arctan2(np.dot(tf_ee[:3, 0], rot[:, 1]), np.dot(tf_ee[:3, 0], rot[:, 0])) % (2 * np.pi)
    return int(np.floor(beta / sphere_map.in_plane_res + 0.5)) % sphere_map.n_bins_in_plane


def turn_test():
    """Turns every sphere point frame about its own z-axis in steps of 30 degrees."""
    sphere_map = ZachariasMap(no_map=True)
    found = {'released': [], 'signed': []}
    for deg in range(0, 360, 30):
        c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
        turn = np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        released, signed = set(), set()
        for k, tf in enumerate(sphere_map.sphere_point_tfs):
            released.add(sphere_map.get_in_plane_rotation_index(tf @ turn, k))
            signed.add(signed_index(sphere_map, tf @ turn, k))
        found['released'].append(sorted(released))
        found['signed'].append(sorted(signed))
    print('turn of the gripper (degrees):', list(range(0, 360, 30)))
    for name, bins in found.items():
        print(f'bin, {name}: {[b[0] if len(b) == 1 else b for b in bins]}')


def indices(tfs, radius, z_max, frames):
    """Flat cell number of each pose in the 6D map: with the released angle, and with the signed angle."""
    idx, inside = own.za5d_indices(tfs, radius, z_max)
    frame = frames[idx[:, 3]]
    x = np.einsum('ni,ni->n', tfs[:, :3, 0], frame[:, :3, 0])
    y = np.einsum('ni,ni->n', tfs[:, :3, 0], frame[:, :3, 1])
    beta = np.arctan2(y, x)
    shape = (round(2 * radius / own.RES), round(2 * radius / own.RES), round(z_max / own.RES), 200, N_BINS)
    flat = []
    for angle in (np.abs(beta), beta % (2 * np.pi)):
        turn = np.floor(angle / (2 * np.pi / N_BINS) + 0.5).astype(int) % N_BINS
        flat.append(np.ravel_multi_index((*idx[inside].T, turn[inside]), shape))
    return flat, inside, shape


def compare(out, robot, n):
    out = pathlib.Path(out)
    size = {'franka': (1.05, 1.35), 'ur5e': (1.10, 1.25)}[robot]
    frames = np.load(out / f'zach_{robot}_last.npz')['tfs']
    tfs = np.load(out / f'first_poses_{robot}.npy', mmap_mode='r')
    parts = [np.load(f)['q'] for f in sorted(out.glob(f'ik_{robot}166_n{n}_*.npz'))]
    truth = ~np.isnan(np.concatenate(parts)[:, 0])
    query, inside, shape = indices(rep.get_evaluation_poses(*size, n, 27)[:len(truth)], *size, frames)
    grids = [np.zeros(np.prod(shape), dtype=bool) for _ in range(2)]
    print(f'{robot}, {len(truth)} evaluation poses, {100 * truth.mean():.2f} % reachable')
    for a in range(0, len(tfs), 500_000):
        cells, _, _ = indices(np.array(tfs[a:a + 500_000]), *size, frames)
        for name, grid, cell, ask in zip(('released', 'signed'), grids, cells, query):
            grid[cell] = True
            pred = np.zeros(len(truth), dtype=bool)
            pred[inside] = grid[ask]
            print(f'{min(a + 500_000, len(tfs)) / 1e6:5.1f}M {name:8s} cells {int(grid.sum()):9d}  accuracy, TPR, FPR: '
                  + ' '.join(f'{v:6.2f}' for v in own.rates(truth, pred)))
    saved = out / f'zach_{robot}_joint_42/{len(tfs)}.npz'
    if saved.exists():
        theirs = np.unpackbits(np.load(saved)['bits'], count=grids[0].size).astype(bool)
        print(f'cells that differ between ZachariasMap and "released" here: {int(np.sum(theirs != grids[0]))}')
    print('filled cells per in-plane bin, released:', grids[0].reshape(-1, N_BINS).sum(axis=0).tolist())
    print('filled cells per in-plane bin, signed:  ', grids[1].reshape(-1, N_BINS).sum(axis=0).tolist())


if __name__ == '__main__':
    turn_test()
    if len(sys.argv) == 4:
        compare(sys.argv[1], sys.argv[2], int(sys.argv[3]))
