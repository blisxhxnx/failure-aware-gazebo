#!/usr/bin/env python3
"""Trajectory-deviation and execution-anomaly monitor (controller independent: works with the Gazebo JTC
and with the hardware adapter alike).

  sub /supervisor/active_trajectory  JointTrajectory being executed (header.stamp = execution start;
                                      empty = nothing executing)
      /joint_states
      /system_state
  pub /failure_event   TRAJECTORY_DEVIATION (joint or TCP error above threshold for `debounce_s`)
                       EXECUTION_ANOMALY  EXECUTION_TIMEOUT (trajectory not finished after duration * factor
                                          + margin) / JOINT_STATE_TIMEOUT (no feedback while executing)
      /monitors/tracking_error  std_msgs/String JSON (t, joint_err_max, tcp_err) -- for calibration/benchmarks

Expected state = planned trajectory interpolated at (now - start - latency_comp). The TCP error uses
forward kinematics of the URDF (failure_aware_core.kinematics) for planned and measured joints.
The nominal tracking lag of the controller is calibrated (tools/tracking_calibration.py); thresholds are
parameters, see README section 11.
"""
import json

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from failure_aware_core.common import ARM_JOINTS, TCP_FRAME, WORLD_FRAME, stamp_to_sec
from failure_aware_core.events import EventPublisher, SystemStateCache
from failure_aware_core.kinematics import ChainFK
from failure_aware_interfaces.msg import FailureEvent
from failure_aware_monitors.geometry import interp_trajectory


class DeviationMonitor(Node):
    def __init__(self):
        super().__init__('deviation_monitor_node')
        dp = self.declare_parameter
        urdf = dp('robot_description', '').value
        self.fk = ChainFK(urdf, WORLD_FRAME, TCP_FRAME) if urdf else None
        if self.fk is None:
            self.get_logger().warn('no robot_description: TCP error disabled, joint error only')
        self.joint_thr = dp('joint_error_threshold', 0.15).value      # rad (nominal max 0.030, calibrated 2026-11-12)
        self.tcp_thr = dp('tcp_error_threshold', 0.020).value         # m (nominal max 5.7 mm, p99 4.3 mm)
        self.debounce = dp('debounce_s', 0.1).value       # sim s; nominal error <= 0.030 rad is 5x below threshold
        self.latency = dp('latency_compensation_s', 0.10).value
        self.timeout_factor = dp('timeout_factor', 1.5).value
        self.timeout_margin = dp('timeout_margin_s', 4.0).value
        self.js_timeout = dp('joint_state_timeout_s', 1.0).value
        self.state = SystemStateCache(self)
        self.events = EventPublisher(self, state_cache=self.state)
        self.traj = None             # (start, times, positions, duration, key)
        self.js = {}
        self.js_stamp = None
        self.over_since = None
        self.reported = set()        # (traj key, kind)
        self.pub_err = self.create_publisher(String, '/monitors/tracking_error', 10)
        self.create_subscription(JointTrajectory, '/supervisor/active_trajectory', self._on_traj, 5)
        self.create_subscription(JointState, '/joint_states', self._on_js, 20)
        self.create_timer(0.05, self._tick)
        self.get_logger().info(f'deviation monitor: joint {self.joint_thr} rad, TCP {self.tcp_thr} m, '
                               f'debounce {self.debounce} s')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_traj(self, m: JointTrajectory):
        if not m.points:
            self.traj = None
            self.over_since = None
            return
        idx = [list(m.joint_names).index(j) for j in ARM_JOINTS]
        times = [stamp_to_sec(p.time_from_start) for p in m.points]
        pos = [[p.positions[i] for i in idx] for p in m.points]
        start = stamp_to_sec(m.header.stamp)
        self.traj = (start, times, pos, times[-1], f'{start:.3f}')
        self.over_since = None

    def _on_js(self, m: JointState):
        for n, p in zip(m.name, m.position):
            self.js[n] = p
        self.js_stamp = self._now()

    def _tcp(self, q):
        return self.fk.fk(dict(zip(ARM_JOINTS, q)))[:3, 3]

    def _tick(self):
        if self.traj is None or not self.state.executing():
            self.over_since = None
            return
        start, times, pos, dur, key = self.traj
        now = self._now()
        if self.js_stamp is None or now - self.js_stamp > self.js_timeout:
            if (key, 'js') not in self.reported:
                self.reported.add((key, 'js'))
                self.events.publish(FailureEvent.TYPE_EXECUTION_ANOMALY, FailureEvent.SEVERITY_CRITICAL, 'joint_states',
                                    description=f'JOINT_STATE_TIMEOUT: no joint feedback for > {self.js_timeout} s')
            return
        if any(j not in self.js for j in ARM_JOINTS):
            return
        t = now - start - self.latency
        q_plan = interp_trajectory(times, pos, t)
        q_act = np.array([self.js[j] for j in ARM_JOINTS])
        jerr = np.abs(q_act - q_plan)
        jmax = float(jerr.max())
        terr = float(np.linalg.norm(self._tcp(q_act) - self._tcp(q_plan))) if self.fk else 0.0
        self.pub_err.publish(String(data=json.dumps({'t': round(now, 3), 'traj': key, 'phase_t': round(t, 3),
                                                     'joint_err_max': round(jmax, 5), 'tcp_err': round(terr, 5)})))
        over = jmax > self.joint_thr or terr > self.tcp_thr
        if over:
            self.over_since = self.over_since or now
            if now - self.over_since >= self.debounce and (key, 'dev') not in self.reported:
                self.reported.add((key, 'dev'))
                j = ARM_JOINTS[int(jerr.argmax())]
                loc = self._tcp(q_act) if self.fk else None
                cond = self.over_since
                st = rclpy.time.Time(seconds=cond, clock_type=self.get_clock().clock_type).to_msg()
                self.events.publish(FailureEvent.TYPE_TRAJECTORY_DEVIATION, FailureEvent.SEVERITY_ERROR, j,
                                    max(terr, jmax),
                                    f'tracking error TCP {terr * 100:.1f} cm, joint {j} {jmax:.3f} rad '
                                    f'(thr {self.tcp_thr * 100:.1f} cm / {self.joint_thr} rad) at t={t:.2f}/{dur:.2f} s',
                                    location=loc, condition_stamp=st)
        else:
            self.over_since = None
        if t > dur * self.timeout_factor + self.timeout_margin and (key, 'timeout') not in self.reported:
            self.reported.add((key, 'timeout'))
            self.events.publish(FailureEvent.TYPE_EXECUTION_ANOMALY, FailureEvent.SEVERITY_ERROR, 'arm_group_controller',
                                t - dur, f'EXECUTION_TIMEOUT: trajectory of {dur:.2f} s still running after {t:.2f} s')


def main(args=None):
    rclpy.init(args=args)
    n = DeviationMonitor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
