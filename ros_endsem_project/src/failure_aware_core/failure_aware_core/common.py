"""Shared constants and small helpers (no ROS graph side effects)."""
import itertools
import math
import os
import threading

import numpy as np
import yaml

ARM_JOINTS = ['joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
              'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6']
WORLD_FRAME = 'world'
BASE_FRAME = 'g_base'
TCP_FRAME = 'suction_tcp'
PLANNING_GROUP = 'arm_group'

FAILURE_NAMES = {0: 'NONE', 2: 'TRAJECTORY_DEVIATION', 3: 'DYNAMIC_OBSTACLE', 6: 'EXECUTION_ANOMALY'}
STATE_NAMES = {0: 'IDLE', 1: 'PERCEPTION', 2: 'PLANNING', 3: 'EXECUTING', 4: 'FAILURE_DETECTED',
               5: 'REPLANNING', 6: 'RECOVERY', 7: 'COMPLETED', 8: 'ABORTED', 9: 'MONITORING', 10: 'SAFE_STOP'}


def default_scene_file():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('failure_aware_bringup'), 'config', 'scene.yaml')
    except Exception:  # pragma: no cover
        return ''


def load_scene(path=''):
    with open(path or default_scene_file()) as f:
        return yaml.safe_load(f)


def object_table(scene):
    """id -> object dict (graspables + dynamic obstacle)."""
    out = {o['id']: dict(o) for o in scene['objects']}
    ob = dict(scene['dynamic_obstacle'])
    ob['shape'] = 'box'
    out[ob['id']] = ob
    return out


class IdGen:
    """Thread-safe unique id generator, e.g. 'grasp_monitor-0003'."""

    def __init__(self, prefix):
        self.prefix = prefix
        self._c = itertools.count(1)
        self._l = threading.Lock()

    def __call__(self):
        with self._l:
            return f'{self.prefix}-{next(self._c):04d}'


# ---------------- geometry ----------------
def quat_from_rpy(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)  # x y z w


def quat_to_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    if i == 0:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if i == 1:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)


def transform_to_matrix(t):
    """geometry_msgs Transform -> 4x4."""
    M = np.eye(4)
    M[:3, :3] = quat_to_matrix((t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
    M[:3, 3] = (t.translation.x, t.translation.y, t.translation.z)
    return M


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def stamp_to_sec(st):
    return st.sec + st.nanosec * 1e-9


def dist(a, b):
    return float(np.linalg.norm(np.asarray(a, float) - np.asarray(b, float)))
