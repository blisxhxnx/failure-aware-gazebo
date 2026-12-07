#!/usr/bin/env python3
"""Failure injector (SIMULATION ONLY): physically changes the Gazebo world to create failures.

  srv /trigger_failure  TriggerFailure
        TRAJECTORY_DEVIATION persistent wrench of `magnitude` N on the forearm link for `obstacle_dimensions.x` s
                             (default 1.5 s) -- the arm is physically pushed off its trajectory
        DYNAMIC_OBSTACLE     obstacle (`target_object_id`, default orange_pillar) teleported to `target_new_pose`
                             (default scene intrusion_xy); magnitude > 0 -> slide there at `magnitude` m/s
  srv /sim/reset_scene  std_srvs/Trigger: release the pump, clear wrenches, restore every object to
                        its scene.yaml pose and park the obstacle.
Nothing here is visible to the system under test except through its sensors.
"""
import threading
import time

import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import Empty
from std_srvs.srv import SetBool, Trigger

from failure_aware_core.common import load_scene, quat_from_rpy
from failure_aware_interfaces.srv import TriggerFailure


class FailureInjector(Node):
    def __init__(self):
        super().__init__('failure_injector')
        self.scene = load_scene(self.declare_parameter('scene_file', '').value)
        self.push_link = self.declare_parameter('deviation_link', 'mycobot_280_pi::joint6_flange').value   # end of the arm: largest lever about the base joint in every pose
        w = self.scene['scene']['world_name']
        self.TZ = self.scene['scene']['table']['top_z']
        self.cb = ReentrantCallbackGroup()
        self.c_pose = self.create_client(SetEntityPose, f'/world/{w}/set_pose', callback_group=self.cb)
        self.c_pump = self.create_client(SetBool, '/gripper/suction', callback_group=self.cb)
        self.pub_wrench = self.create_publisher(EntityWrench, f'/world/{w}/wrench/persistent', 10)
        self.pub_clear = self.create_publisher(Entity, f'/world/{w}/wrench/clear', 10)
        self.pub_detach = {o['id']: self.create_publisher(Empty, f'/sim/suction/{o["id"]}/detach', 10)
                           for o in self.scene['objects']}
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_service(TriggerFailure, '/trigger_failure', self._trigger, callback_group=self.cb)
        self.create_service(Trigger, '/sim/reset_scene', self._reset, callback_group=self.cb)
        self.get_logger().info('failure injector ready (simulation only)')

    # ------------------------------------------------------------ helpers
    def _wait(self, f, t=10.0):
        t0 = time.time()
        while not f.done() and time.time() - t0 < t:
            time.sleep(0.01)
        return f.result() if f.done() else None

    def set_pose(self, name, xyz, yaw=0.0):
        req = SetEntityPose.Request()
        req.entity.name, req.entity.type = name, Entity.MODEL
        req.pose.position.x, req.pose.position.y, req.pose.position.z = (float(v) for v in xyz)
        q = quat_from_rpy(0, 0, yaw)
        req.pose.orientation.x, req.pose.orientation.y, req.pose.orientation.z, req.pose.orientation.w = q
        r = self._wait(self.c_pose.call_async(req))
        return bool(r and r.success)

    def _obj(self, oid):
        for o in self.scene['objects']:
            if o['id'] == oid:
                return o
        ob = self.scene['dynamic_obstacle']
        return ob if ob['id'] == oid else None

    def _rest_z(self, o):
        return self.TZ + o['size'][2] / 2 + 0.001

    # ------------------------------------------------------------ services
    def _reset(self, req, res):
        if self.c_pump.wait_for_service(timeout_sec=2.0):
            self._wait(self.c_pump.call_async(SetBool.Request(data=False)))
        self.pub_clear.publish(Entity(name=self.push_link, type=Entity.LINK))
        # release EVERY suction joint explicitly: an aborted task may have left an object physically attached,
        # and set_pose on an attached child model has no lasting effect
        for _ in range(3):
            for p in self.pub_detach.values():
                p.publish(Empty())
            time.sleep(0.2)
        time.sleep(0.5)
        ok = True
        for o in self.scene['objects']:
            ok &= self.set_pose(o['id'], (o['xy'][0], o['xy'][1], self._rest_z(o)), o['yaw'])
        ob = self.scene['dynamic_obstacle']
        ok &= self.set_pose(ob['id'], (ob['parked_xy'][0], ob['parked_xy'][1], self._rest_z(ob)))
        res.success, res.message = ok, 'scene restored' if ok else 'some set_pose calls failed'
        self.get_logger().info(res.message)
        return res

    def _trigger(self, req: TriggerFailure.Request, res: TriggerFailure.Response):
        t = req.failure_type
        p = req.target_new_pose.position
        has_pose = not (p.x == 0.0 and p.y == 0.0 and p.z == 0.0)
        try:
            if t == TriggerFailure.Request.TYPE_TRAJECTORY_DEVIATION:
                force = req.magnitude or 50.0          # must exceed the joint effort limits (2-5 Nm) to deflect the arm
                dur = req.obstacle_dimensions.x or 1.5
                # push TANGENTIALLY (perpendicular to the arm's vertical plane) so that the force always produces
                # torque about the base joint, whatever the arm's current orientation
                d = np.array([0.0, 1.0])
                try:
                    t = self.tf.lookup_transform('world', self.push_link.split('::')[-1], rclpy.time.Time()).transform
                    r = np.array([t.translation.x, t.translation.y])
                    if np.linalg.norm(r) > 0.02:
                        d = np.array([-r[1], r[0]]) / np.linalg.norm(r)
                except Exception:  # noqa: BLE001
                    pass
                w = EntityWrench()
                w.entity.name, w.entity.type = self.push_link, Entity.LINK
                w.wrench.force.x, w.wrench.force.y = float(force * d[0]), float(force * d[1])
                self.pub_wrench.publish(w)
                threading.Timer(dur, lambda: self.pub_clear.publish(Entity(name=self.push_link, type=Entity.LINK))).start()
                msg = f'pushing {self.push_link} with {force} N for {dur} s'
            elif t == TriggerFailure.Request.TYPE_DYNAMIC_OBSTACLE:
                ob = self._obj(req.target_object_id or self.scene['dynamic_obstacle']['id'])
                xy = (p.x, p.y) if has_pose else tuple(self.scene['dynamic_obstacle']['intrusion_xy'])
                z = self._rest_z(ob)
                if req.magnitude > 0:     # slide in from 12 cm to the side at `magnitude` m/s
                    start = np.array(xy) + np.array([0.0, 0.12])
                    n = max(int(0.12 / req.magnitude / 0.1), 1)
                    for k in range(n + 1):
                        q = start + (np.array(xy) - start) * k / n
                        self.set_pose(ob['id'], (q[0], q[1], z))
                        time.sleep(0.1)
                else:
                    self.set_pose(ob['id'], (xy[0], xy[1], z))
                msg = f'{ob["id"]} placed at ({xy[0]:.3f}, {xy[1]:.3f})'
            else:
                res.success, res.message = False, f'unsupported failure type {t}'
                return res
            res.success, res.message = True, msg
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, repr(e)
        self.get_logger().warn(f'[INJECT] {res.message}')
        return res


def main(args=None):
    rclpy.init(args=args)
    n = FailureInjector()
    ex = MultiThreadedExecutor(num_threads=3)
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
