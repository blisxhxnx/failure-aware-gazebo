#!/usr/bin/env python3
"""Simulated suction pump for the myCobot 280 Pi (SIMULATION ONLY).

Hardware-neutral API (identical to failure_aware_hardware on the real robot):
    /gripper/suction   std_srvs/SetBool   true = pump on (vacuum), false = pump off + vent

Physics emulation: a vacuum seal forms only if the suction cup lip is actually on an object's
top face (cup centre within `seal_radius` of the face centre horizontally and within
`seal_gap` vertically, face roughly horizontal). Only then is the Gazebo DetachableJoint for that
object attached. Otherwise the pump runs but nothing is held -- exactly like a real pump.

The real 280 Pi pump has NO pressure/vacuum sensor, so this node deliberately does not report
"object attached" on the hardware-neutral API. The sim-only topic /sim/gripper/attached_object exists for
ground-truth metrics only and is never read by planners/monitors.
"""
import math
import threading
import time

import numpy as np
import rclpy
import rclpy.executors
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

from failure_aware_core.common import load_scene, quat_to_matrix, transform_to_matrix, TCP_FRAME, WORLD_FRAME


class SuctionGripperSim(Node):
    def __init__(self):
        super().__init__('suction_gripper_sim')
        self.declare_parameter('scene_file', '')
        self.declare_parameter('seal_radius', 0.011)   # horizontal tolerance cup centre <-> face centre
        self.declare_parameter('seal_gap', 0.009)      # vertical tolerance (cup lip compliance)
        self.scene = load_scene(self.get_parameter('scene_file').value)
        self.objects = {o['id']: o for o in self.scene['objects']}
        self.seal_radius = self.get_parameter('seal_radius').value
        self.seal_gap = self.get_parameter('seal_gap').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.gt = {}            # object id -> 4x4 world pose (simulator ground truth)
        self.gt_stamp = 0.0
        self.lock = threading.Lock()
        self.pump_on = False
        self.attached = ''
        self.joint_state = {o: 'unknown' for o in self.objects}

        self.pub_attach = {o: self.create_publisher(Empty, f'/sim/suction/{o}/attach', 10) for o in self.objects}
        self.pub_detach = {o: self.create_publisher(Empty, f'/sim/suction/{o}/detach', 10) for o in self.objects}
        for o in self.objects:
            self.create_subscription(String, f'/sim/suction/{o}/state',
                                     lambda m, o=o: self._on_joint_state(o, m), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_attached_gt = self.create_publisher(String, '/sim/gripper/attached_object', latched)
        # ground truth is read ON DEMAND (500 Hz stream; bridge is lazy) -> see _refresh_gt()
        self._gt_event = threading.Event()
        self._gt_lock = threading.Lock()
        self._gt_node = rclpy.create_node('suction_gripper_sim_gt')   # spun only inside _refresh_gt
        self._gt_exec = rclpy.executors.SingleThreadedExecutor()
        self._gt_exec.add_node(self._gt_node)
        self.cbg = ReentrantCallbackGroup()
        self.create_service(SetBool, '/gripper/suction', self._on_suction, callback_group=self.cbg)

        # DetachableJoint attaches at load time -> release everything once at start-up
        self._release_all_done = False
        self.create_timer(0.5, self._startup_release)
        self.create_timer(0.5, self._publish_state)
        self.get_logger().info(f'Simulated suction gripper ready for {list(self.objects)}')

    # ------------------------------------------------------------------ inputs
    def _on_joint_state(self, obj, msg):
        self.joint_state[obj] = msg.data

    def _on_gt(self, msg: TFMessage):
        with self.lock:
            for t in msg.transforms:
                name = t.child_frame_id
                if name in self.objects:
                    self.gt[name] = transform_to_matrix(t.transform)
            self.gt_stamp = time.time()
        self._gt_event.set()

    def _refresh_gt(self, timeout=2.0):
        """Subscribe to simulator ground truth only for the duration of one query.

        The temporary subscription lives on a private helper node that is spun ONLY by the
        calling thread. Creating/destroying it on the main node while the MultiThreadedExecutor
        was waiting on it crashed the node (rclpy InvalidHandle: destruction was requested)."""
        with self._gt_lock:
            self._gt_event.clear()
            sub = self._gt_node.create_subscription(TFMessage, '/sim/ground_truth/poses', self._on_gt, 1)
            t_end = time.time() + timeout
            try:
                while not self._gt_event.is_set() and time.time() < t_end:
                    self._gt_exec.spin_once(timeout_sec=0.05)
            finally:
                self._gt_node.destroy_subscription(sub)
            return self._gt_event.is_set()

    def _startup_release(self):
        if self._release_all_done:
            return
        for o in self.objects:
            self.pub_detach[o].publish(Empty())
        if all(s == 'detached' for s in self.joint_state.values()):
            self._release_all_done = True
            self.get_logger().info('All suction joints released (start-up).')

    def _publish_state(self):
        self.pub_attached_gt.publish(String(data=self.attached))

    # ------------------------------------------------------------------ service
    def _tcp_world(self):
        t = self.tf_buffer.lookup_transform(WORLD_FRAME, TCP_FRAME, rclpy.time.Time())
        return transform_to_matrix(t.transform)

    def _find_seal(self, T_tcp):
        tip = T_tcp[:3, 3]
        approach = T_tcp[:3, 2]                  # +z of tcp = approach direction (should point down)
        best, best_d = '', 1e9
        with self.lock:
            items = list(self.gt.items())
        for oid, T in items:
            o = self.objects[oid]
            h = o['size'][2]
            up = T[:3, 2]
            if up[2] < 0.94:                      # object tipped over -> no flat top face
                continue
            face = T[:3, 3] + up * (h / 2.0)
            d = face - tip
            horiz = math.hypot(d[0], d[1])
            vert = abs(d[2])
            if approach[2] > -0.94:               # cup not pointing down onto the face
                continue
            if horiz <= self.seal_radius and vert <= self.seal_gap and horiz + vert < best_d:
                best, best_d = oid, horiz + vert
        return best

    def _on_suction(self, req, res):
        if req.data:
            self.pump_on = True
            if self.attached:
                res.success, res.message = True, 'pump on (already sealed)'
                return res
            try:
                T_tcp = self._tcp_world()
            except Exception as e:  # noqa: BLE001
                res.success, res.message = True, f'pump on; tcp pose unavailable ({e})'
                return res
            if not self._refresh_gt():
                self.get_logger().error('no simulator pose data; cannot evaluate seal')
            oid = self._find_seal(T_tcp)
            if oid:
                self.pub_attach[oid].publish(Empty())
                self.attached = oid
                self.get_logger().info(f'vacuum seal formed on {oid}')
            else:
                self.get_logger().info('pump on, but no object under the suction cup')
            res.success, res.message = True, 'pump on'
        else:
            self.pump_on = False
            if self.attached:
                self.pub_detach[self.attached].publish(Empty())
                self.get_logger().info(f'vented, released {self.attached}')
                self.attached = ''
            res.success, res.message = True, 'pump off'
        self._publish_state()
        return res


def main(args=None):
    rclpy.init(args=args)
    n = SuctionGripperSim()
    ex = rclpy.executors.MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
