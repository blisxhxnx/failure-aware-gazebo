"""Minimal serial-chain forward kinematics parsed from a URDF string.

Used by the monitors to compare *expected* (from the planned joint trajectory) and *actual*
end-effector positions without a round trip to MoveIt at 50 Hz.
"""
import xml.etree.ElementTree as ET

import numpy as np


def _rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, a):
    k = np.asarray(axis, float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


class ChainFK:
    def __init__(self, urdf_xml: str, root: str, tip: str):
        r = ET.fromstring(urdf_xml)
        by_child = {}
        for j in r.findall('joint'):
            o = j.find('origin')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            ax = j.find('axis')
            axis = [float(v) for v in ax.get('xyz').split()] if ax is not None else [1, 0, 0]
            T = np.eye(4)
            T[:3, :3] = _rpy_matrix(*rpy)
            T[:3, 3] = xyz
            by_child[j.find('child').get('link')] = dict(
                name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'), T=T, axis=axis)
        chain = []
        link = tip
        while link != root:
            if link not in by_child:
                raise ValueError(f'{tip} is not below {root}')
            chain.append(by_child[link])
            link = by_child[link]['parent']
        self.chain = list(reversed(chain))
        self.joint_names = [j['name'] for j in self.chain if j['type'] in ('revolute', 'continuous')]

    def fk(self, q: dict) -> np.ndarray:
        """q: joint name -> angle. Returns 4x4 pose of tip in root."""
        M = np.eye(4)
        for j in self.chain:
            M = M @ j['T']
            if j['type'] in ('revolute', 'continuous'):
                R = np.eye(4)
                R[:3, :3] = _axis_angle(j['axis'], q.get(j['name'], 0.0))
                M = M @ R
        return M
