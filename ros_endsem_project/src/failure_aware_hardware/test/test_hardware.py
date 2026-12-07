import time

import numpy as np
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from failure_aware_core.common import ARM_JOINTS
from failure_aware_hardware.backends import MockBackend
from failure_aware_hardware.hardware_adapter_node import validate_trajectory

LIM = {j: (-2.8, 2.8, 2.0) for j in ARM_JOINTS}


def traj(points, dt=1.0, names=ARM_JOINTS):
    jt = JointTrajectory(joint_names=list(names))
    for k, p in enumerate(points):
        t = dt * (k + 1)
        jt.points.append(JointTrajectoryPoint(positions=list(p), time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
    return jt


def test_valid_trajectory_accepted():
    ok, why, P, T = validate_trajectory(traj([[0.1] * 6, [0.2] * 6]), LIM, np.zeros(6))
    assert ok and P.shape == (2, 6) and np.allclose(T, [1, 2])


def test_joint_limit_rejected():
    ok, why, *_ = validate_trajectory(traj([[0.1] * 6, [3.0] + [0.2] * 5]), LIM, np.zeros(6))
    assert not ok and 'outside limits' in why


def test_velocity_rejected():
    ok, why, *_ = validate_trajectory(traj([[2.5] * 6], dt=0.5), LIM, np.zeros(6))
    assert not ok and 'velocity' in why


def test_wrong_joint_names_and_bad_timing():
    assert not validate_trajectory(traj([[0.1] * 6], names=['a'] * 6), LIM, None)[0]
    jt = traj([[0.1] * 6, [0.2] * 6])
    jt.points[1].time_from_start = jt.points[0].time_from_start
    assert not validate_trajectory(jt, LIM, np.zeros(6))[0]


def test_reordered_joint_names_mapped():
    names = list(reversed(ARM_JOINTS))
    ok, _, P, _ = validate_trajectory(traj([[0.0, 0.0, 0.0, 0.0, 0.0, 0.3]], names=names), LIM, np.zeros(6))
    assert ok and P[0, 0] == 0.3                      # value of joint2_to_joint1 lands in column 0


def test_mock_disabled_does_not_move_and_enabled_tracks():
    m = MockBackend(initial=[0.0] * 6, vmax=5.0)
    m.command([0.5] * 6)
    time.sleep(0.05)
    assert np.allclose(m.read(), 0.0)                 # servos released -> no motion
    m.enable(True)
    m.command([0.5] * 6)
    t0 = time.time()
    while time.time() - t0 < 1.0 and not np.allclose(m.read(), 0.5, atol=1e-3):
        time.sleep(0.01)
    assert np.allclose(m.read(), 0.5, atol=1e-3)
    m.stop()
    assert ('pump', True) not in m.log


# ---- hardware-integration additions (2026-11-19) ----
import math  # noqa: E402

import pytest  # noqa: E402

from failure_aware_hardware.backends import BackendError, MyCobotBackend  # noqa: E402
from failure_aware_hardware.hardware_adapter_node import HW_LIMITS_DEG, apply_hw_limits  # noqa: E402


def test_hw_limits_tighten_urdf():
    urdf = {'joint3_to_joint2': (-2.4434, 2.4434, 2.0), 'joint2_to_joint1': (-1.0, 1.0, 2.0)}
    lim = apply_hw_limits(urdf, margin_deg=2.0)
    assert math.isclose(lim['joint3_to_joint2'][1], math.radians(133))      # 140 deg URDF -> 135 - 2 datasheet
    assert lim['joint2_to_joint1'][:2] == (-1.0, 1.0)                        # already tighter: unchanged
    assert set(lim) == set(HW_LIMITS_DEG)
    ok, why, *_ = validate_trajectory(traj([[0.0, math.radians(138), 0, 0, 0, 0]], dt=2.0), lim, np.zeros(6))
    assert not ok and 'joint3_to_joint2' in why


class FakeMC:
    def __init__(self):
        self.calls = []

    def get_angles(self):
        return [10.0, -20.0, 30.0, 0.0, 0.0, 90.0]

    def send_angles(self, a, s):
        self.calls.append(('send', a, s))

    def set_basic_output(self, pin, lvl):
        self.calls.append(('out', pin, lvl))


def test_joint_sign_offset_roundtrip():
    be = MyCobotBackend(signs=[1, -1, 1, 1, 1, 1], offsets=[0, 0, 0.1, 0, 0, 0])
    be.mc = FakeMC()
    q = be.read()
    assert math.isclose(q[1], math.radians(20.0)) and math.isclose(q[2], math.radians(30.0) + 0.1)
    be.command(q, speed=20)
    _, sent, spd = be.mc.calls[-1]
    assert np.allclose(sent, [10.0, -20.0, 30.0, 0.0, 0.0, 90.0], atol=0.01) and spd == 20


def test_pump_atom_sequence_and_mode_checks():
    be = MyCobotBackend()
    be.mc = FakeMC()
    be.pump(True)
    be.pump(False)
    assert [c[1:] for c in be.mc.calls] == [(5, 0), (5, 1), (2, 0), (2, 1)]
    assert (MyCobotBackend(pump_mode='gpio').pump_pin, MyCobotBackend(pump_mode='gpio').valve_pin) == (20, 21)
    with pytest.raises(BackendError):
        MyCobotBackend(pump_mode='gpio', mode='socket')
    with pytest.raises(BackendError):
        MyCobotBackend(pump_mode='vacuum')
    with pytest.raises(BackendError):
        MyCobotBackend(signs=[2, 1, 1, 1, 1, 1])
