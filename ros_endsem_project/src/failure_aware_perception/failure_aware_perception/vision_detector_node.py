#!/usr/bin/env python3
"""RGB-D object detector node.

  sub  /camera/color/image_raw, /camera/depth/image_raw   (approximately time-synchronised)
       /camera/color/camera_info                          (intrinsics K)
       TF  world <- <image frame_id>                      (extrinsics, from the URDF via robot_state_publisher)
  pub  /perception/detections   PerceptionArray (per-frame raw detections, world frame, stamp = image stamp)
       /perception/debug_image  sensor_msgs/Image (bgr8, boxes + ids + confidence; every `debug_every` frames)
       /perception/detector_stats std_msgs/String (JSON: processing ms, frame interval, counts)

Frames that cannot be processed (no camera_info yet, no TF, mismatched sizes, non-float depth) are
dropped with a throttled warning -- never published as empty detections.
"""
import json
import time

import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

# Large images over best-effort UDP get dropped when fragmented (measured: 0.63 Hz of 1.9 Hz) -> reliable
IMG_QOS = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from failure_aware_core.common import WORLD_FRAME, load_scene, quat_from_rpy, transform_to_matrix
from failure_aware_interfaces.msg import PerceptionArray, PerceptionObject
from failure_aware_perception.detector import RGBDDetector, draw_debug


class VisionDetectorNode(Node):
    def __init__(self):
        super().__init__('vision_detector_node')
        dp = self.declare_parameter
        self.scene = load_scene(dp('scene_file', '').value)
        self.backend = dp('backend', 'hsv').value
        if self.backend != 'hsv':
            self.get_logger().warn(f'backend "{self.backend}" not available (no GPU/torch/weights); using hsv')
        self.det = RGBDDetector(self.scene, min_area=dp('min_area', 12).value,
                                occlusion_ratio=dp('occlusion_ratio', 0.55).value,
                                max_radius=dp('max_radius', 0.38).value)
        self.debug_every = dp('debug_every', 2).value
        self.bridge = CvBridge()
        self.K = None
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.n = 0
        self.last_stamp = None
        self.pub = self.create_publisher(PerceptionArray, '/perception/detections', 5)
        self.pub_dbg = self.create_publisher(Image, '/perception/debug_image', 1)
        self.pub_stats = self.create_publisher(String, '/perception/detector_stats', 5)
        self.create_subscription(CameraInfo, dp('info_topic', '/camera/color/camera_info').value,
                                 self._on_info, IMG_QOS)
        rgb = message_filters.Subscriber(self, Image, dp('rgb_topic', '/camera/color/image_raw').value,
                                         qos_profile=IMG_QOS)
        dep = message_filters.Subscriber(self, Image, dp('depth_topic', '/camera/depth/image_raw').value,
                                         qos_profile=IMG_QOS)
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb, dep], queue_size=4,
                                                                slop=dp('sync_slop', 0.05).value)
        self.sync.registerCallback(self._on_frame)
        self.get_logger().info(f'RGB-D detector ready (backend hsv, {len(self.det.models)} object models)')

    def _on_info(self, m):
        K = np.array(m.k, float).reshape(3, 3)
        if K[0, 0] > 0:
            self.K = K

    def _on_frame(self, rgb_msg, depth_msg):
        t0 = time.perf_counter()
        if self.K is None:
            self.get_logger().warn('no camera_info yet; frame dropped', throttle_duration_sec=5.0)
            return
        try:
            tf = self.tf.lookup_transform(WORLD_FRAME, rgb_msg.header.frame_id, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'no TF {WORLD_FRAME}<-{rgb_msg.header.frame_id}: {e}', throttle_duration_sec=5.0)
            return
        rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'rgb8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
        if depth.dtype == np.uint16:                      # real RealSense-style depth in mm
            depth = depth.astype(np.float32) / 1000.0
            depth[depth == 0] = np.nan
        depth = depth.astype(np.float32, copy=False)
        if depth.shape != rgb.shape[:2]:
            self.get_logger().warn(f'rgb {rgb.shape[:2]} / depth {depth.shape} size mismatch; frame dropped',
                                   throttle_duration_sec=5.0)
            return
        dets = self.det.detect(rgb, depth, self.K, transform_to_matrix(tf.transform))
        out = PerceptionArray()
        out.header.stamp = rgb_msg.header.stamp
        out.header.frame_id = WORLD_FRAME
        for d in dets:
            o = PerceptionObject()
            o.id, o.label, o.object_class = d.id, d.color, d.cls      # label = colour name
            o.pose.header = out.header
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (float(v) for v in d.center)
            q = quat_from_rpy(0.0, 0.0, d.yaw)
            o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
            o.dimensions.x, o.dimensions.y, o.dimensions.z = (float(v) for v in d.size)
            o.confidence = float(d.confidence)
            o.is_occluded = bool(d.partial)
            o.is_obstacle = d.cls in ('pillar', 'unknown')
            o.detection_status = PerceptionObject.STATUS_TENTATIVE
            o.pixel_area = int(d.pixels)
            o.last_seen = rgb_msg.header.stamp
            out.objects.append(o)
        self.pub.publish(out)
        self.n += 1
        if self.debug_every and self.n % self.debug_every == 0 and self.pub_dbg.get_subscription_count():
            dbg = self.bridge.cv2_to_imgmsg(draw_debug(rgb, dets), 'bgr8')
            dbg.header = rgb_msg.header
            self.pub_dbg.publish(dbg)
        st = rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec * 1e-9
        interval = st - self.last_stamp if self.last_stamp is not None else 0.0
        self.last_stamp = st
        self.pub_stats.publish(String(data=json.dumps({
            'stamp': st, 'proc_ms': round((time.perf_counter() - t0) * 1e3, 2), 'frame_interval_s': round(interval, 4),
            'n': len(dets), 'ids': [d.id for d in dets]})))


def main(args=None):
    rclpy.init(args=args)
    n = VisionDetectorNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
