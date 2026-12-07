#!/usr/bin/env python3
"""Hardware adapter for the physical myCobot 280 Pi: exposes EXACTLY the interfaces the simulation provides,
so MoveIt, the monitors and the supervisor run unchanged.

  action /arm_group_controller/follow_joint_trajectory  control_msgs/FollowJointTrajectory
  pub    /joint_states                                   sensor_msgs/JointState (ARM_JOINTS, radians)
         /arm_group_controller/controller_state          control_msgs/JointTrajectoryControllerState
         /hardware/status                                std_msgs/String JSON
  srv    /gripper/suction   std_srvs/SetBool  (pump on / off+vent, vendor pin sequence)
         /hardware/enable   std_srvs/SetBool  (true: power on + servos focused; false: servos released)
  sub    /emergency_stop    std_msgs/Bool     (true: stop now, abort goal, latch; false: clear latch)

Safety (motion is NEVER commanded unless all hold):
  * starts DISABLED: trajectories are rejected until /hardware/enable true (explicit arming);
  * e-stop latch rejects / aborts goals until cleared AND re-enabled;
  * every trajectory is validated before execution: joint names, joint limits (URDF), per-segment velocity
    (<= vel_limit_factor * URDF velocity limit), start within `start_tolerance` of the measured state;
  * watchdog: no valid feedback for `watchdog_s` while executing -> stop + abort;
  * streaming at `stream_rate_hz` with fresh-mode position commands (latest overrides).
Backends: 'serial' (/dev/ttyAMA0 @ 1000000 on the Pi), 'socket' (MyCobot280Socket ip:port), 'mock' (software).
"""
import json
import math
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectoryPoint

from failure_aware_core.common import ARM_JOINTS, stamp_to_sec
from failure_aware_hardware.backends import BackendError, MockBackend, MyCobotBackend


# Elephant Robotics myCobot 280 Pi joint ranges (datasheet, degrees). The URDF is slightly wider for some joints
# (J2 +-140, J4 +-150); the firmware clamps such targets, which would end in a "goal not reached" abort, so the
# adapter rejects them up front with a clear reason instead.
HW_LIMITS_DEG = {'joint2_to_joint1': (-168, 168), 'joint3_to_joint2': (-135, 135), 'joint4_to_joint3': (-150, 150),
                 'joint5_to_joint4': (-145, 145), 'joint6_to_joint5': (-165, 165), 'joint6output_to_joint6': (-180, 180)}


def apply_hw_limits(lim, margin_deg=0.0):
    """Intersect URDF limits {joint: (lo, hi, vel)} with the datasheet ranges (shrunk by margin_deg)."""
    out = dict(lim)
    for j, (lo_d, hi_d) in HW_LIMITS_DEG.items():
        lo_h, hi_h = math.radians(lo_d + margin_deg), math.radians(hi_d - margin_deg)
        lo, hi, v = out.get(j, (lo_h, hi_h, 1.0))
        out[j] = (max(lo, lo_h), min(hi, hi_h), v)
    return out


def urdf_limits(urdf_xml):
    lim = {}
    if not urdf_xml:
        return lim
    for j in ET.fromstring(urdf_xml).findall('joint'):
        l = j.find('limit')
        if j.get('name') in ARM_JOINTS and l is not None:
            lim[j.get('name')] = (float(l.get('lower')), float(l.get('upper')), float(l.get('velocity', 1.0)))
    return lim


def validate_trajectory(jt, limits, current, start_tol=0.1, vel_factor=1.2):
    """Returns (ok, reason, positions[N,6] in ARM_JOINTS order, times[N])."""
    names = list(jt.joint_names)
    if sorted(names) != sorted(ARM_JOINTS):
        return False, f'joint names {names} != {ARM_JOINTS}', None, None
    if not jt.points:
        return False, 'empty trajectory', None, None
    idx = [names.index(j) for j in ARM_JOINTS]
    P = np.array([[p.positions[i] for i in idx] for p in jt.points], float)
    T = np.array([stamp_to_sec(p.time_from_start) for p in jt.points], float)
    if np.any(np.diff(T) <= 0) or T[-1] <= 0:
        return False, 'time_from_start not strictly increasing', None, None
    for k, j in enumerate(ARM_JOINTS):
        if j in limits:
            lo, hi, v = limits[j]
            if P[:, k].min() < lo - 1e-3 or P[:, k].max() > hi + 1e-3:
                return False, f'{j} outside limits [{lo:.2f}, {hi:.2f}]', None, None
            Q = np.vstack([current, P]) if current is not None else P
            TT = np.concatenate([[0.0], T]) if current is not None else T
            vel = np.abs(np.diff(Q[:, k])) / np.maximum(np.diff(TT), 1e-6)
            if vel.size and vel.max() > v * vel_factor:
                return False, f'{j} velocity {vel.max():.2f} rad/s > {v * vel_factor:.2f}', None, None
    if current is not None and np.max(np.abs(P[0] - current)) > start_tol and T[0] < 0.05:
        return False, f'first point {np.max(np.abs(P[0] - current)):.3f} rad from the measured state', None, None
    return True, 'ok', P, T


class HardwareAdapter(Node):
    def __init__(self, backend=None):
        super().__init__('hardware_adapter_node')
        dp = self.declare_parameter
        kind = dp('backend', 'mock').value
        # 10 Hz streaming + 10 Hz feedback: every pymycobot call is a round trip on the shared serial/socket link
        # (~15-40 ms); 20 + 20 Hz saturated it in mock timing estimates and starves get_angles -> watchdog trips.
        self.rate = dp('stream_rate_hz', 10.0).value
        self.watchdog = dp('watchdog_s', 1.0).value
        self.start_tol = dp('start_tolerance', 0.10).value
        self.vel_factor = dp('vel_limit_factor', 1.2).value
        self.goal_tol = dp('goal_tolerance', 0.05).value
        self.limits = urdf_limits(dp('robot_description', '').value)
        if dp('enforce_hw_limits', True).value:
            self.limits = apply_hw_limits(self.limits, dp('hw_limit_margin_deg', 2.0).value)
        if backend is not None:
            self.be = backend
        elif kind == 'mock':
            self.be = MockBackend(initial=dp('mock_initial', [0.0, 0.35, -1.25, -0.65, 0.0, 0.0]).value)
        else:
            self.be = MyCobotBackend(mode=kind, port=dp('port', '/dev/ttyAMA0').value, baud=dp('baud', 1000000).value,
                                     ip=dp('ip', '192.168.1.159').value, tcp_port=dp('tcp_port', 9000).value,
                                     speed=dp('speed_percent', 50).value, pump_mode=dp('pump_mode', 'atom').value,
                                     pump_pin=dp('pump_pin', -1).value, valve_pin=dp('valve_pin', -1).value,
                                     signs=list(dp('joint_signs', [1.0] * 6).value),
                                     offsets=list(dp('joint_offsets', [0.0] * 6).value))
        self.kind = kind
        self.enabled = False
        self.estop = False
        self.pump = False
        self.q = None
        self.q_stamp = 0.0
        self.executing = False
        self.lock = threading.Lock()
        self.connected = False
        try:
            self.be.connect()
            self.connected = True
        except BackendError as e:
            self.get_logger().error(str(e))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_js = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_cs = self.create_publisher(JointTrajectoryControllerState, '/arm_group_controller/controller_state', 10)
        self.pub_status = self.create_publisher(String, '/hardware/status', latched)
        self.cb = ReentrantCallbackGroup()
        self.create_service(SetBool, '/gripper/suction', self._on_suction, callback_group=self.cb)
        self.create_service(SetBool, '/hardware/enable', self._on_enable, callback_group=self.cb)
        self.create_subscription(Bool, '/emergency_stop', self._on_estop, 10, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / dp('feedback_rate_hz', 10.0).value, self._read, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0, self._status, callback_group=MutuallyExclusiveCallbackGroup())
        self._as = ActionServer(self, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory',
                                execute_callback=self._execute, goal_callback=self._on_goal,
                                cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=self.cb)
        self.get_logger().info(f'hardware adapter: backend={kind} connected={self.connected}; motors DISABLED until '
                               f'/hardware/enable true')

    # ------------------------------------------------------------ feedback
    def _read(self):
        if not self.connected:
            return
        try:
            q = self.be.read()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'feedback read failed: {e}', throttle_duration_sec=5.0)
            q = None
        if q is None:
            return
        with self.lock:
            self.q, self.q_stamp = list(q), time.time()
        js = JointState(name=list(ARM_JOINTS), position=[float(v) for v in q])
        js.header.stamp = self.get_clock().now().to_msg()
        self.pub_js.publish(js)

    def _status(self):
        self.pub_status.publish(String(data=json.dumps({
            'backend': self.kind, 'connected': self.connected, 'enabled': self.enabled, 'estop': self.estop,
            'executing': self.executing, 'pump': self.pump, 'feedback_age_s': round(time.time() - self.q_stamp, 2)
            if self.q_stamp else None})))

    # ------------------------------------------------------------ services / safety
    def _on_enable(self, req, res):
        if req.data and self.estop:
            res.success, res.message = False, 'e-stop latched: publish /emergency_stop false first'
            return res
        try:
            self.be.enable(req.data)
            self.enabled = bool(req.data)
            res.success, res.message = True, 'motors enabled' if req.data else 'servos released'
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, f'enable failed: {e}'
        self.get_logger().warn(res.message)
        return res

    def _on_estop(self, m):
        if m.data and not self.estop:
            self.estop = True
            self.enabled = False
            try:
                self.be.stop()
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'stop on e-stop failed: {e}')
            self.get_logger().error('EMERGENCY STOP: motion stopped, goals rejected until cleared and re-enabled')
        elif not m.data and self.estop:
            self.estop = False
            self.get_logger().warn('e-stop cleared (re-enable with /hardware/enable)')

    def _on_suction(self, req, res):
        try:
            self.be.pump(req.data)
            self.pump = bool(req.data)
            res.success, res.message = True, 'pump on' if req.data else 'pump off'
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, f'pump command failed: {e}'
        return res

    # ------------------------------------------------------------ trajectory execution
    def _on_goal(self, goal):
        if not (self.connected and self.enabled) or self.estop or self.executing:
            self.get_logger().warn(f'trajectory rejected: connected={self.connected} enabled={self.enabled} '
                                   f'estop={self.estop} busy={self.executing}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        res = FollowJointTrajectory.Result()
        with self.lock:
            cur = np.array(self.q) if self.q is not None else None
        ok, why, P, T = validate_trajectory(gh.request.trajectory, self.limits, cur, self.start_tol, self.vel_factor)
        if not ok:
            self.get_logger().error(f'trajectory refused: {why}')
            res.error_code, res.error_string = FollowJointTrajectory.Result.INVALID_GOAL, why
            gh.abort()
            return res
        self.executing = True
        t0 = time.time()
        period = 1.0 / self.rate
        try:
            while True:
                t = time.time() - t0
                if gh.is_cancel_requested:
                    self.be.stop()
                    gh.canceled()
                    res.error_string = 'canceled'
                    return res
                if self.estop or not self.enabled:
                    self.be.stop()
                    res.error_code, res.error_string = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED, 'e-stop/disabled'
                    gh.abort()
                    return res
                if time.time() - self.q_stamp > self.watchdog:
                    self.be.stop()
                    res.error_code, res.error_string = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED, 'feedback watchdog'
                    self.get_logger().error('feedback watchdog: no joint feedback, motion stopped')
                    gh.abort()
                    return res
                k = int(np.searchsorted(T, t))
                if k >= len(T):
                    q_ref = P[-1]
                else:
                    t_a = T[k - 1] if k > 0 else 0.0
                    q_a = P[k - 1] if k > 0 else (cur if cur is not None else P[0])
                    f = (t - t_a) / max(T[k] - t_a, 1e-6)
                    q_ref = q_a + f * (P[k] - q_a)
                self.be.command(list(q_ref))
                with self.lock:
                    q = np.array(self.q) if self.q is not None else q_ref
                st = JointTrajectoryControllerState(joint_names=list(ARM_JOINTS))
                st.header.stamp = self.get_clock().now().to_msg()
                st.reference = JointTrajectoryPoint(positions=[float(v) for v in q_ref])
                st.feedback = JointTrajectoryPoint(positions=[float(v) for v in q])
                st.error = JointTrajectoryPoint(positions=[float(a - b) for a, b in zip(q_ref, q)])
                self.pub_cs.publish(st)
                if t >= T[-1]:
                    if np.max(np.abs(q - P[-1])) <= self.goal_tol:
                        break
                    if t > T[-1] + 2.0:
                        res.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                        res.error_string = f'goal not reached: {np.max(np.abs(q - P[-1])):.3f} rad'
                        gh.abort()
                        return res
                time.sleep(period)
            res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            gh.succeed()
            return res
        finally:
            self.executing = False


def main(args=None):
    rclpy.init(args=args)
    n = HardwareAdapter()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.be.stop()
            n.be.close()
        except Exception:  # noqa: BLE001
            pass
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
