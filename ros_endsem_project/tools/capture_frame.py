"""Save one synchronized RGB-D frame + K + T_world_optical (+ sim ground truth for GRADING only) to .npz
Usage: capture_frame.py <out_prefix>"""
import sys, time
import cv2, numpy as np, rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from failure_aware_core.common import transform_to_matrix
rclpy.init(); n = Node('capture_frame', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
b = CvBridge(); got = {}; gt = {}
n.create_subscription(Image, '/camera/color/image_raw', lambda m: got.__setitem__('rgb', m), 1)
n.create_subscription(Image, '/camera/depth/image_raw', lambda m: got.__setitem__('depth', m), 1)
n.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: got.__setitem__('info', m), 1)
n.create_subscription(TFMessage, '/sim/ground_truth/poses', lambda m: gt.update({t.child_frame_id: [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z] for t in m.transforms}), 1)
tfb = Buffer(); TransformListener(tfb, n)
t0 = time.time()
while (len(got) < 3 or not gt or got['rgb'].header.stamp != got['depth'].header.stamp) and time.time() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.05)
T = None
while T is None and time.time() - t0 < 40:
    try: T = transform_to_matrix(tfb.lookup_transform('world', got['rgb'].header.frame_id, rclpy.time.Time()).transform)
    except Exception: rclpy.spin_once(n, timeout_sec=0.1)
out = sys.argv[1] if len(sys.argv) > 1 else 'frame'
rgb = b.imgmsg_to_cv2(got['rgb'], 'rgb8'); d = b.imgmsg_to_cv2(got['depth'], 'passthrough').astype(np.float32)
np.savez_compressed(out + '.npz', rgb=rgb, depth=d, K=np.array(got['info'].k).reshape(3, 3), T=T,
                    gt_names=np.array(list(gt.keys())), gt_pos=np.array(list(gt.values())))
cv2.imwrite(out + '_rgb.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
print('saved', out + '.npz', 'stamp-synced', got['rgb'].header.stamp == got['depth'].header.stamp)
