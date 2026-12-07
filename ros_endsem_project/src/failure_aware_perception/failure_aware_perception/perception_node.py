#!/usr/bin/env python3
"""Scene tracker: per-frame detections -> persistent objects (target, obstacles, held object), occlusion reasoning.

  sub  /perception/detections   PerceptionArray (vision_detector_node)
       /camera/depth/image_raw   depth frames (buffered by stamp; used to classify missed detections as
                                 occluded / out of view / removed)
       /camera/color/camera_info, TF world<-camera, TF world<-suction_tcp (held object follows the cup)
       /system_state             target / held object / phase from the supervisor
  pub  /perception/objects       PerceptionArray (tracked objects incl. OCCLUDED/LOST/HELD status)
       /perception/markers       MarkerArray (box, label with id/status/confidence, velocity arrow)
       /perception/stats         String JSON (detection latency, update rate, per-object status)
       /failure_event            EXECUTION_ANOMALY(PERCEPTION_TIMEOUT) -- safety net if the camera stops
"""
import collections
import json
import math

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

IMG_QOS = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from failure_aware_core.common import TCP_FRAME, WORLD_FRAME, quat_from_rpy, stamp_to_sec, transform_to_matrix
from failure_aware_core.events import EventPublisher, SystemStateCache
from failure_aware_interfaces.msg import FailureEvent, PerceptionArray, PerceptionObject, SystemState
from failure_aware_perception import tracker as trk

COLORS = {'red': (0.9, 0.1, 0.1), 'blue': (0.1, 0.3, 0.95), 'green': (0.1, 0.8, 0.2), 'yellow': (0.95, 0.85, 0.1),
          'purple': (0.6, 0.2, 0.8), 'orange': (1.0, 0.5, 0.0)}


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        dp = self.declare_parameter
        self.trk = trk.Tracker(confirm_hits=dp('confirm_hits', 2).value,
                               removal_frames=dp('removal_frames', 3).value,
                               lost_keep_s=dp('lost_keep_s', 10.0).value)
        self.timeout_s = dp('perception_timeout_s', 3.0).value
        self.bridge = CvBridge()
        self.K = None
        self.depth_buf = collections.deque(maxlen=8)        # (stamp, Image msg)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.state = SystemStateCache(self)
        self.events = EventPublisher(self, state_cache=self.state)
        self.last_det_stamp = None
        self.last_det_wall = None
        self.timeout_reported = False
        self.rate_hist = collections.deque(maxlen=20)
        self.pub = self.create_publisher(PerceptionArray, '/perception/objects', 5)
        self.pub_mk = self.create_publisher(MarkerArray, '/perception/markers', 2)
        self.pub_stats = self.create_publisher(String, '/perception/stats', 5)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self._on_info, IMG_QOS)
        self.create_subscription(Image, '/camera/depth/image_raw', lambda m: self.depth_buf.append(
            (stamp_to_sec(m.header.stamp), m)), IMG_QOS)
        self.create_subscription(PerceptionArray, '/perception/detections', self._on_dets, 5)
        self.create_timer(1.0, self._check_timeout)
        self.get_logger().info('perception tracker ready')

    def _on_info(self, m):
        K = np.array(m.k, float).reshape(3, 3)
        if K[0, 0] > 0:
            self.K = K

    def _depth_for(self, stamp):
        best, bd = None, 0.06
        for s, m in self.depth_buf:
            if abs(s - stamp) < bd:
                best, bd = m, abs(s - stamp)
        return best

    def _lookup(self, child):
        try:
            return transform_to_matrix(self.tf.lookup_transform(WORLD_FRAME, child, rclpy.time.Time()).transform)
        except Exception:  # noqa: BLE001
            return None

    # ------------------------------------------------------------ main update
    def _on_dets(self, msg: PerceptionArray):
        stamp = stamp_to_sec(msg.header.stamp)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_det_stamp is not None and stamp > self.last_det_stamp:
            self.rate_hist.append(stamp - self.last_det_stamp)
        self.last_det_stamp = stamp
        self.last_det_wall = now
        self.timeout_reported = False
        dets = [self._to_det(o) for o in msg.objects]
        dmsg = self._depth_for(stamp)
        vis = None
        if dmsg is not None and self.K is not None:
            T = self._lookup(dmsg.header.frame_id)
            if T is not None:
                depth = self.bridge.imgmsg_to_cv2(dmsg, 'passthrough').astype(np.float32)
                vis = lambda c, s: trk.depth_visibility(depth, self.K, T, c, s)  # noqa: E731
        st = self.state.msg
        tcp = None
        if st.held_object_id:
            Ttcp = self._lookup(TCP_FRAME)
            tcp = Ttcp[:3, 3] if Ttcp is not None else None
        evs = self.trk.update(dets, stamp, vis, st.held_object_id, tcp)
        for kind, oid, info in evs:
            if kind in ('new', 'lost', 'reappeared', 'dropped'):
                self.get_logger().info(f'scene: {kind} {oid}' + (f' ({info})' if info else ''))
        self._publish(msg.header.stamp, st)
        latency = now - stamp
        self.pub_stats.publish(String(data=json.dumps({
            'stamp': stamp, 'latency_s': round(latency, 4),
            'rate_hz': round(1.0 / np.mean(self.rate_hist), 2) if self.rate_hist else 0.0,
            'objects': {t.id: [trk.STATUS_NAMES[t.status], round(t.confidence, 3)] for t in self.trk.tracks.values()}})))

    @staticmethod
    def _to_det(o):
        class D:
            pass
        d = D()
        d.id, d.cls, d.color = o.id, o.object_class, o.label        # label carries the colour name
        d.known = not o.id.startswith('unknown_')
        p = o.pose.pose
        d.center = np.array([p.position.x, p.position.y, p.position.z])
        d.size = np.array([o.dimensions.x, o.dimensions.y, o.dimensions.z])
        q = p.orientation
        d.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        d.confidence, d.partial, d.pixels = o.confidence, o.is_occluded, o.pixel_area
        return d

    # ------------------------------------------------------------ events
    def _check_timeout(self):
        if not self.state.active_task() or self.timeout_reported:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_det_wall is None or now - self.last_det_wall > self.timeout_s:
            self.timeout_reported = True
            self.events.publish(FailureEvent.TYPE_EXECUTION_ANOMALY, FailureEvent.SEVERITY_ERROR, 'camera',
                                self.timeout_s, f'PERCEPTION_TIMEOUT: no detections for > {self.timeout_s:.1f} s')

    # ------------------------------------------------------------ output
    def _publish(self, stamp, st):
        out = PerceptionArray()
        out.header.stamp = stamp
        out.header.frame_id = WORLD_FRAME
        ma = MarkerArray()
        clr = Marker(action=Marker.DELETEALL)
        clr.header.frame_id = WORLD_FRAME
        ma.markers.append(clr)
        for i, t in enumerate(sorted(self.trk.tracks.values(), key=lambda x: x.id)):
            o = PerceptionObject()
            o.id, o.label, o.object_class = t.id, t.color, t.cls
            o.pose.header = out.header
            o.pose.pose.position = Point(x=float(t.center[0]), y=float(t.center[1]), z=float(t.center[2]))
            q = quat_from_rpy(0.0, 0.0, t.yaw)
            o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
            o.dimensions.x, o.dimensions.y, o.dimensions.z = (float(v) for v in t.size)
            o.linear_velocity.x, o.linear_velocity.y, o.linear_velocity.z = (float(v) for v in t.velocity)
            o.confidence = float(t.confidence) if t.status != trk.LOST else 0.0
            o.is_target = t.id == st.target_object_id
            o.is_obstacle = t.cls in ('pillar', 'unknown')
            o.is_occluded = t.status == trk.OCCLUDED or t.partial
            o.detection_status = t.status
            o.pixel_area = t.pixels
            s = int(t.last_seen)
            o.last_seen.sec, o.last_seen.nanosec = s, int((t.last_seen - s) * 1e9)
            out.objects.append(o)
            rgb = COLORS.get(t.color, (0.7, 0.7, 0.7))
            alpha = {trk.TRACKED: 0.85, trk.TENTATIVE: 0.4, trk.OCCLUDED: 0.35, trk.LOST: 0.12, trk.HELD: 0.85}[t.status]
            m = Marker(ns='objects', id=i, type=Marker.CUBE if t.cls != 'cylinder' else Marker.CYLINDER)
            m.header.frame_id = WORLD_FRAME
            m.pose = o.pose.pose
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in t.size)
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=alpha)
            ma.markers.append(m)
            tx = Marker(ns='labels', id=i, type=Marker.TEXT_VIEW_FACING)
            tx.header.frame_id = WORLD_FRAME
            tx.pose.position = Point(x=float(t.center[0]), y=float(t.center[1]), z=float(t.center[2] + t.size[2] / 2 + 0.03))
            tx.pose.orientation.w = 1.0
            tx.scale.z = 0.014
            tx.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            tx.text = (f'{"* " if o.is_target else ""}{t.id}\n{trk.STATUS_NAMES[t.status]} {o.confidence:.2f}\n'
                       f'({t.center[0]:.3f},{t.center[1]:.3f},{t.center[2]:.3f})')
            ma.markers.append(tx)
        self.pub.publish(out)
        self.pub_mk.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    n = PerceptionNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
