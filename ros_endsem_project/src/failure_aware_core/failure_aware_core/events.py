"""Shared helpers for failure detectors: FailureEvent publishing and a cached view of /system_state."""
import threading

from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from failure_aware_core.common import FAILURE_NAMES, IdGen
from failure_aware_interfaces.msg import FailureEvent, SystemState

EVENT_TOPIC = '/failure_event'
STATE_TOPIC = '/system_state'
EVENT_QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
STATE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SystemStateCache:
    """Latest SystemState published by the supervisor (thread-safe)."""

    def __init__(self, node, callback_group=None):
        self._lock = threading.Lock()
        self._msg = SystemState()
        self.received = False
        node.create_subscription(SystemState, STATE_TOPIC, self._cb, STATE_QOS, callback_group=callback_group)

    def _cb(self, m):
        with self._lock:
            self._msg = m
            self.received = True

    @property
    def msg(self) -> SystemState:
        with self._lock:
            return self._msg

    def executing(self):
        return self.msg.current_state in (SystemState.STATE_EXECUTING, SystemState.STATE_MONITORING)

    def active_task(self):
        return self.msg.current_state not in (SystemState.STATE_IDLE, SystemState.STATE_COMPLETED,
                                              SystemState.STATE_ABORTED)


class EventPublisher:
    def __init__(self, node, source=None, state_cache=None):
        self.node = node
        self.source = source or node.get_name()
        self.ids = IdGen(self.source)
        self.state = state_cache
        self.pub = node.create_publisher(FailureEvent, EVENT_TOPIC, EVENT_QOS)

    def publish(self, ftype, severity, entity='', magnitude=0.0, description='', location=None,
                condition_stamp=None):
        e = FailureEvent()
        e.stamp = self.node.get_clock().now().to_msg()
        e.failure_type = int(ftype)
        e.error_magnitude = float(magnitude)
        e.affected_entity_id = str(entity)
        e.description = description
        e.event_id = self.ids()
        e.source = self.source
        e.severity = int(severity)
        e.robot_state = int(self.state.msg.current_state) if self.state is not None else 0
        if location is not None:
            e.location = Point(x=float(location[0]), y=float(location[1]), z=float(location[2]))
        e.recovery_status = FailureEvent.RECOVERY_PENDING
        e.condition_stamp = condition_stamp if condition_stamp is not None else e.stamp
        self.pub.publish(e)
        self.node.get_logger().warn(f'FAILURE {e.event_id} {FAILURE_NAMES.get(e.failure_type, "?")} '
                                    f'entity={entity} mag={magnitude:.4f}: {description}')
        return e.event_id
