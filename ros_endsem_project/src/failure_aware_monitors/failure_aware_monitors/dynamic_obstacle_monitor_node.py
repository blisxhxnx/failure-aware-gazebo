#!/usr/bin/env python3
"""Dynamic-obstacle monitor: does any perceived obstacle block the part of the route still ahead?

  sub /perception/objects         obstacles (is_obstacle; TRACKED/OCCLUDED/TENTATIVE)
      /supervisor/active_route    PoseArray: TCP route being executed (empty = none)
      /system_state, TF world<-suction_tcp
  pub /failure_event  DYNAMIC_OBSTACLE
        severity CRITICAL: obstacle within `stop_distance` of the TCP, or blocks the route within
                           `stop_distance` ahead -> stop now
        severity ERROR   : blocks the route further ahead (time to collision reported)
      /monitors/obstacle_status  std_msgs/String JSON (min clearance, blocking ids, ttc) -- metrics
  srv /check_trajectory_safety  CheckTrajectorySafety
        Samples the trajectory, checks every sample with MoveIt (/check_state_validity, planning scene
        incl. perceived obstacles) AND the FK TCP position against the perceived obstacle boxes.
"""
import json
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray
from moveit_msgs.srv import GetStateValidity
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from failure_aware_core.common import (ARM_JOINTS, PLANNING_GROUP, TCP_FRAME, WORLD_FRAME, stamp_to_sec,
                                       transform_to_matrix)
from failure_aware_core.events import EventPublisher, SystemStateCache
from failure_aware_core.kinematics import ChainFK
from failure_aware_core.moveit_client import MoveItClient
from failure_aware_interfaces.msg import FailureEvent, PerceptionArray, PerceptionObject
from failure_aware_interfaces.srv import CheckTrajectorySafety
from failure_aware_monitors.geometry import box_distance, first_intersection, remaining_route


class DynamicObstacleMonitor(Node):
    def __init__(self):
        super().__init__('dynamic_obstacle_monitor_node')
        dp = self.declare_parameter
        urdf = dp('robot_description', '').value
        self.fk = ChainFK(urdf, WORLD_FRAME, TCP_FRAME) if urdf else None
        # intrusion corridor around the route. Smaller than the graph planner's 3 cm PLANNING margin: trajectories
        # are already collision-checked by MoveIt; this detects obstacles that enter the swept path afterwards.
        self.clearance = dp('clearance', 0.015).value
        self.stop_dist = dp('stop_distance', 0.06).value
        self.contact_dist = dp('contact_distance', 0.02).value
        self.nominal_speed = dp('nominal_tcp_speed', 0.05).value
        self.lock = threading.Lock()
        self.obstacles = {}
        self.route = None
        self.route_key = ''
        self.reported = set()
        self.state = SystemStateCache(self, MutuallyExclusiveCallbackGroup())
        self.events = EventPublisher(self, state_cache=self.state)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.mc = MoveItClient(self)
        self.cbg = ReentrantCallbackGroup()
        self.pub_status = self.create_publisher(String, '/monitors/obstacle_status', 5)
        self.create_subscription(PerceptionArray, '/perception/objects', self._on_objs, 5,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(PoseArray, '/supervisor/active_route', self._on_route, 5,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self._tick, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(CheckTrajectorySafety, '/check_trajectory_safety', self._check_traj,
                            callback_group=self.cbg)
        self.get_logger().info(f'dynamic obstacle monitor: clearance {self.clearance} m, stop {self.stop_dist} m')

    def _on_objs(self, m):
        obs = {}
        for o in m.objects:
            if o.is_obstacle and o.detection_status in (PerceptionObject.STATUS_TRACKED, PerceptionObject.STATUS_OCCLUDED,
                                                         PerceptionObject.STATUS_TENTATIVE) and o.confidence > 0.2:
                p = o.pose.pose.position
                obs[o.id] = (np.array([p.x, p.y, p.z]), np.array([o.dimensions.x, o.dimensions.y, o.dimensions.z]),
                             np.array([o.linear_velocity.x, o.linear_velocity.y, o.linear_velocity.z]))
        with self.lock:
            self.obstacles = obs

    def _on_route(self, m: PoseArray):
        with self.lock:
            if not m.poses:
                self.route, self.route_key = None, ''
                return
            self.route = np.array([[p.position.x, p.position.y, p.position.z] for p in m.poses])
            self.route_key = f'{stamp_to_sec(m.header.stamp):.3f}'

    def _tcp(self):
        try:
            return transform_to_matrix(self.tf.lookup_transform(WORLD_FRAME, TCP_FRAME, rclpy.time.Time()).transform)[:3, 3]
        except Exception:  # noqa: BLE001
            return None

    def _tick(self):
        with self.lock:
            route, key, obs = self.route, self.route_key, dict(self.obstacles)
        tcp = self._tcp()
        status = {'min_clearance': None, 'blocking': [], 'ttc': None, 'route': bool(route is not None)}
        if tcp is None:
            return
        if route is None or not self.state.executing():
            if obs:
                status['min_clearance'] = round(min(box_distance(tcp, c, s / 2) for c, s, _ in obs.values()), 4)
            self.pub_status.publish(String(data=json.dumps(status)))
            return
        ahead = remaining_route(route, tcp)
        min_c = np.inf
        held = self.state.msg.held_object_id
        for oid, (c, s, v) in obs.items():
            if oid == held or (held and np.linalg.norm(c - tcp) < 0.06):
                continue                      # the object on the cup is never an obstacle to itself
            d_tcp = box_distance(tcp, c, s / 2)
            hit, dmin = first_intersection(ahead, c, s, self.clearance)
            min_c = min(min_c, dmin, d_tcp)
            # only an obstacle that the REMAINING route runs into counts (or imminent contact): a nearby obstacle the
            # robot is moving away from must not block the escape after an emergency stop
            if hit is None and d_tcp > self.contact_dist:
                continue
            ttc = (hit if hit is not None else 0.0) / max(self.nominal_speed, 1e-3)
            status['blocking'].append(oid)
            status['ttc'] = ttc if status['ttc'] is None else min(status['ttc'], ttc)
            critical = d_tcp <= self.contact_dist or (hit is not None and hit <= self.stop_dist)
            rk = (key, oid)
            if rk in self.reported:
                continue
            self.reported.add(rk)
            speed = float(np.linalg.norm(v[:2]))
            self.events.publish(
                FailureEvent.TYPE_DYNAMIC_OBSTACLE,
                FailureEvent.SEVERITY_CRITICAL if critical else FailureEvent.SEVERITY_ERROR, oid,
                float(hit if hit is not None else 0.0),
                f'{oid} blocks the route {"at the TCP" if hit is None else f"{hit * 100:.1f} cm ahead"} '
                f'(TCP distance {d_tcp * 100:.1f} cm, min clearance {dmin * 100:.1f} cm, '
                f'obstacle speed {speed * 100:.1f} cm/s, ttc~{ttc:.1f} s)', location=c)
        status['min_clearance'] = None if min_c == np.inf else round(float(min_c), 4)
        self.pub_status.publish(String(data=json.dumps(status)))

    # ------------------------------------------------------------ service
    def _check_traj(self, req, res):
        jt = req.trajectory
        res.is_safe, res.collision_entity, res.time_to_collision = True, '', -1.0
        if not jt.points:
            return res
        idx = [list(jt.joint_names).index(j) for j in ARM_JOINTS]
        with self.lock:
            obs = dict(self.obstacles)
        step = max(1, len(jt.points) // 25)
        for k in list(range(0, len(jt.points), step)) + [len(jt.points) - 1]:
            p = jt.points[k]
            q = [p.positions[i] for i in idx]
            t = stamp_to_sec(p.time_from_start)
            if self.fk is not None:
                tcp = self.fk.fk(dict(zip(ARM_JOINTS, q)))[:3, 3]
                for oid, (c, s, _) in obs.items():
                    if box_distance(tcp, c, s / 2) <= self.clearance * 0.5:
                        res.is_safe, res.collision_entity, res.time_to_collision = False, oid, t
                        return res
            ok, names = self.mc.state_valid(q)
            if not ok:
                res.is_safe, res.collision_entity, res.time_to_collision = False, names or 'unknown', t
                return res
        return res


def main(args=None):
    rclpy.init(args=args)
    n = DynamicObstacleMonitor()
    ex = MultiThreadedExecutor(num_threads=4)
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
