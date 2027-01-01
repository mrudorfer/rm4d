"""Checks that share no code with the rm4d package: own map indices, own forward kinematics from the URDF."""
import xml.etree.ElementTree as ElementTree

import numpy as np

RES = 0.05


def rm4d_indices(tfs, radius, z_max):
    """Vectorised 4D index of each pose, and a mask of the poses inside the map."""
    pos, axis = tfs[:, :3, 3], tfs[:, :3, 2]
    horizontal = np.hypot(axis[:, 0], axis[:, 1])
    psi = np.arctan2(axis[:, 1], axis[:, 0])
    x_star = -(np.cos(psi) * pos[:, 0] + np.sin(psi) * pos[:, 1])
    y_star = np.sin(psi) * pos[:, 0] - np.cos(psi) * pos[:, 1]
    n_xy, n_z = round(2 * radius / RES), round(z_max / RES)
    theta = np.floor(np.degrees(np.arctan2(horizontal, axis[:, 2])) / 5.0).clip(0, 35)
    idx = np.stack([np.floor(pos[:, 2] / RES), theta,
                    np.floor((x_star + radius) / RES), np.floor((y_star + radius) / RES)], axis=1).astype(int)
    return idx, np.all((idx >= 0) & (idx < [n_z, 36, n_xy, n_xy]), axis=1)


def sphere_axes(n=200):
    """Approach vectors of the spiral points of Saff and Kuijlaars (pointing to the sphere centre)."""
    h = -1 + 2 * np.arange(n) / (n - 1)
    phi = np.zeros(n)
    for k in range(1, n - 1):
        phi[k] = (phi[k - 1] + 3.6 / np.sqrt(n * (1 - h[k] ** 2))) % (2 * np.pi)
    s = np.sqrt(1 - h ** 2)
    return -np.stack([s * np.cos(phi), s * np.sin(phi), h], axis=1)


def za5d_indices(tfs, radius, z_max):
    """Vectorised index for the 5D map."""
    pos = tfs[:, :3, 3]
    n_xy, n_z = round(2 * radius / RES), round(z_max / RES)
    axes = sphere_axes()
    sphere = np.concatenate([np.argmax(part @ axes.T, axis=1)
                             for part in np.array_split(tfs[:, :3, 2], len(tfs) // 50000 + 1)])
    idx = np.column_stack([np.floor((pos[:, :2] + radius) / RES), np.floor(pos[:, 2] / RES), sphere]).astype(int)
    return idx, np.all((idx >= 0) & (idx < [n_xy, n_xy, n_z, 200]), axis=1)


def predict(grid, idx, inside):
    out = np.zeros(len(idx), dtype=bool)
    out[inside] = grid[tuple(idx[inside].T)]
    return out


def rates(truth, pred):
    """accuracy, true positive rate, false positive rate in percent"""
    return (100 * np.mean(truth == pred), 100 * np.mean(pred[truth]), 100 * np.mean(pred[~truth]))


def _rot(axis, angle):
    x, y, z = axis / np.linalg.norm(axis)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def _vec(element, name, default):
    return np.array([float(v) for v in element.get(name).split()]) if element is not None and element.get(name) \
        else np.array(default, dtype=float)


class UrdfArm:
    """Forward kinematics of the chain that ends with the joint `tip`, base 1 cm above the ground as in rm4d."""

    def __init__(self, urdf, tip):
        joints = {j.find('child').get('link'): j for j in ElementTree.parse(urdf).getroot().findall('joint')}
        link = next(child for child, j in joints.items() if j.get('name') == tip)
        self.steps = []
        while link in joints:
            joint = joints[link]
            origin = joint.find('origin')
            r, p, y = _vec(origin, 'rpy', [0, 0, 0])
            fixed = np.eye(4)
            fixed[:3, :3] = _rot(np.array([0, 0, 1.]), y) @ _rot(np.array([0, 1., 0]), p) @ _rot(np.array([1., 0, 0]), r)
            fixed[:3, 3] = _vec(origin, 'xyz', [0, 0, 0])
            moving = joint.get('type') in ('revolute', 'continuous')
            self.steps.insert(0, (fixed, _vec(joint.find('axis'), 'xyz', [1, 0, 0]) if moving else None))
            link = joint.find('parent').get('link')

    def fk(self, q):
        tf = np.eye(4)
        tf[2, 3] = 0.01
        angles = iter(q)
        for fixed, axis in self.steps:
            tf = tf @ fixed
            if axis is not None:
                turn = np.eye(4)
                turn[:3, :3] = _rot(axis, next(angles))
                tf = tf @ turn
        return tf


def pose_error(a, b):
    """mm and degrees"""
    # the chord formula stays accurate for tiny angles, where arccos of the trace does not
    chord = np.linalg.norm(a[:3, :3] - b[:3, :3]) / (2 * np.sqrt(2))
    return 1000 * np.linalg.norm(a[:3, 3] - b[:3, 3]), np.degrees(2 * np.arcsin(min(1.0, chord)))
