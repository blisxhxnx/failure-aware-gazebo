#!/usr/bin/env python3
"""HSV probe for calibrating scene.yaml `colors` on the real camera.

  python3 hsv_probe.py                         # grab one frame from /camera/color/image_raw (live ROS topic)
  python3 hsv_probe.py --topic /camera/camera/color/image_raw
  python3 hsv_probe.py --image frame.png       # or a saved image
  python3 hsv_probe.py --npz test_frame.npz    # or a recorded frame (key 'rgb')
  ... --at 240 180                             # non-interactive: print the HSV at pixel (x, y) and exit

Interactive: a window opens; LEFT-CLICK on an object prints the median HSV of a 7x7 patch and a suggested
scene.yaml range (H +-6, S lower bound -60, V lower bound -120; click several faces). Press 's' to save the frame as probe_frame.png, 'q' to quit.
OpenCV convention as in the detector: H in [0, 180], S and V in [0, 255]. Red wraps around H=0/180.
"""
import argparse
import sys

import numpy as np


def grab_ros(topic, timeout=10.0):
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node('hsv_probe')
    got = {}
    node.create_subscription(Image, topic, lambda m: got.setdefault('m', m), qos_profile_sensor_data)
    t_end = node.get_clock().now().nanoseconds + timeout * 1e9
    while 'm' not in got and node.get_clock().now().nanoseconds < t_end:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if 'm' not in got:
        sys.exit(f'no image on {topic} within {timeout} s (is the camera driver running? check: ros2 topic list)')
    return CvBridge().imgmsg_to_cv2(got['m'], 'bgr8')


def patch_hsv(bgr, x, y, r=3):
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    p = hsv[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1].reshape(-1, 3)
    return np.median(p, axis=0).astype(int)


def suggestion(h, s, v):
    lo_s, lo_v = max(50, s - 60), max(40, v - 120)      # wide V: shaded side faces are much darker
    if h <= 8 or h >= 172:                              # red wraps around H = 0/180: two ranges
        return f'[[0, {lo_s}, {lo_v}, 8, 255, 255], [172, {lo_s}, {lo_v}, 180, 255, 255]]'
    return f'[[{max(0, h - 6)}, {lo_s}, {lo_v}, {min(180, h + 6)}, 255, 255]]'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--topic', default='/camera/color/image_raw')
    ap.add_argument('--image')
    ap.add_argument('--npz')
    ap.add_argument('--at', type=int, nargs=2, metavar=('X', 'Y'))
    a = ap.parse_args()
    import cv2
    if a.image:
        bgr = cv2.imread(a.image)
    elif a.npz:
        rgb = np.load(a.npz)['rgb']
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    else:
        bgr = grab_ros(a.topic)
    if bgr is None:
        sys.exit('could not load the image')
    if a.at:
        h, s, v = patch_hsv(bgr, *a.at)
        print(f'pixel {tuple(a.at)}: H={h} S={s} V={v}   suggested range: {suggestion(h, s, v)}')
        return

    def on_click(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN:
            h, s, v = patch_hsv(bgr, x, y)
            print(f'pixel ({x},{y}): H={h} S={s} V={v}   suggested range: {suggestion(h, s, v)}', flush=True)
    cv2.namedWindow('hsv_probe')
    cv2.setMouseCallback('hsv_probe', on_click)
    print('left-click objects; s = save frame, q = quit')
    while True:
        cv2.imshow('hsv_probe', bgr)
        k = cv2.waitKey(50) & 0xFF
        if k == ord('s'):
            cv2.imwrite('probe_frame.png', bgr)
            print('saved probe_frame.png')
        if k in (ord('q'), 27):
            break
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
