#!/usr/bin/env python3
"""Recovery manager: classifies failure events and issues one RecoveryDirective per real problem.

  sub /failure_event     FailureEvent (all detectors)
      /recovery/report   FailureEvent (supervisor: recovery_status IN_PROGRESS/SUCCEEDED/FAILED/ABORTED)
      /system_state
  pub /recovery/directive  RecoveryDirective
      /recovery/status     std_msgs/String JSON (counters, mean recovery time, last decisions)
Topics only (no service calls between recovery manager and supervisor -> no circular waits).
"""
import collections
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from failure_aware_core.common import FAILURE_NAMES, stamp_to_sec
from failure_aware_core.events import EVENT_QOS, EVENT_TOPIC, SystemStateCache
from failure_aware_interfaces.msg import FailureEvent, RecoveryDirective, SystemState
from failure_aware_recovery.policy import ACTION_NAMES, RecoveryPolicy


class RecoveryManager(Node):
    def __init__(self):
        super().__init__('recovery_manager_node')
        dp = self.declare_parameter
        self.policy = RecoveryPolicy(max_total=dp('max_total_recoveries', 8).value,
                                     dedup_s=dp('dedup_window_s', 2.0).value)
        for k, name in ((2, 'deviation'), (3, 'obstacle')):
            self.policy.limits[k] = dp(f'max_attempts_{name}', self.policy.limits[k]).value
        self.state = SystemStateCache(self)
        self.task = ''
        self.issued = {}                       # event_id -> (time, type)
        self.stats = collections.Counter()
        self.recovery_times = []
        self.history = collections.deque(maxlen=30)
        self.pub = self.create_publisher(RecoveryDirective, '/recovery/directive', EVENT_QOS)
        self.pub_status = self.create_publisher(String, '/recovery/status', 5)
        self.create_subscription(FailureEvent, EVENT_TOPIC, self._on_event, EVENT_QOS)
        self.create_subscription(FailureEvent, '/recovery/report', self._on_report, EVENT_QOS)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info(f'recovery manager ready; limits {self.policy.limits}, total {self.policy.max_total}')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_event(self, e: FailureEvent):
        st = self.state.msg
        if st.task_id != self.task:
            self.task = st.task_id
            self.policy.reset_task(st.task_id)
        active = st.current_state not in (SystemState.STATE_IDLE, SystemState.STATE_COMPLETED,
                                          SystemState.STATE_ABORTED) and bool(st.task_id)
        d = self.policy.decide(e.event_id, e.failure_type, e.severity, e.affected_entity_id, e.description,
                               self._now(), active, st.task_id)
        name = FAILURE_NAMES.get(e.failure_type, '?')
        self.stats[f'events_{name}'] += 1
        if d.ignored:
            self.stats['ignored'] += 1
            self.get_logger().info(f'IGNORED {e.event_id} {name} ({e.affected_entity_id}): {d.reason}')
            self.history.append({'event': e.event_id, 'type': name, 'decision': 'IGNORED', 'reason': d.reason})
            return
        m = RecoveryDirective()
        m.stamp = self.get_clock().now().to_msg()
        m.event_id, m.failure_type, m.action = e.event_id, e.failure_type, d.action
        m.attempt, m.max_attempts = d.attempt, d.max_attempts
        m.stop_immediately, m.wait_s = d.stop_immediately, d.wait_s
        m.reason = d.reason
        self.pub.publish(m)
        self.issued[e.event_id] = (stamp_to_sec(e.condition_stamp) or self._now(), e.failure_type)
        self.stats[f'directive_{ACTION_NAMES[d.action]}'] += 1
        self.history.append({'event': e.event_id, 'type': name, 'decision': ACTION_NAMES[d.action],
                             'attempt': d.attempt, 'reason': d.reason})
        self.get_logger().warn(f'DIRECTIVE {ACTION_NAMES[d.action]} for {e.event_id} {name} '
                               f'(attempt {d.attempt}/{d.max_attempts}, stop={d.stop_immediately}): {d.reason}')

    def _on_report(self, r: FailureEvent):
        done = r.recovery_status in (FailureEvent.RECOVERY_SUCCEEDED, FailureEvent.RECOVERY_FAILED,
                                     FailureEvent.RECOVERY_ABORTED)
        self.policy.report(r.event_id, done)
        if r.recovery_status == FailureEvent.RECOVERY_SUCCEEDED:
            self.stats['recovered'] += 1
            t0 = self.issued.get(r.event_id, (None,))[0]
            if t0:
                self.recovery_times.append(stamp_to_sec(r.stamp) - t0)
        elif r.recovery_status in (FailureEvent.RECOVERY_FAILED, FailureEvent.RECOVERY_ABORTED):
            self.stats['recovery_failed'] += 1

    def _publish_status(self):
        rt = self.recovery_times
        self.pub_status.publish(String(data=json.dumps({
            'task': self.task, 'counters': dict(self.stats),
            'mean_recovery_time_s': round(sum(rt) / len(rt), 3) if rt else None,
            'recent': list(self.history)[-8:]})))


def main(args=None):
    rclpy.init(args=args)
    n = RecoveryManager()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
