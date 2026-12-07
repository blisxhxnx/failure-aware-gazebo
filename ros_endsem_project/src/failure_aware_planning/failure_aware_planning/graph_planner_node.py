#!/usr/bin/env python3
"""Graph (lattice) route planner for the TCP: A* and incremental LPA*.

Interfaces
  action  /graph_plan                 failure_aware_interfaces/GraphPlan
  sub     /perception/objects         failure_aware_interfaces/PerceptionArray  (obstacle updates)
  pub     /graph_planner/markers      visualization_msgs/MarkerArray            (route, A* route, obstacles)

Obstacles = perceived objects with is_obstacle=True, plus any perceived object whose id is listed in
the goal's avoid_obstacle_ids (e.g. the non-target objects for a low route). Obstacle changes are
accumulated between requests and handed to LPA* as the set of vertices whose incident edge costs
changed, so the next request repairs the previous search instead of starting over.

A* comparison (goal.compare_with_astar) runs on a SEPARATE mirror graph with its own (cold) edge
cache so that its timing is not helped by LPA*'s warmed cache.
"""
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, PoseArray
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from failure_aware_core.common import WORLD_FRAME, load_scene, quat_from_rpy
from failure_aware_interfaces.action import GraphPlan
from failure_aware_interfaces.msg import PerceptionArray, PerceptionObject
from failure_aware_planning import moveit_bridge as mb
from failure_aware_planning.astar_planner import AStarPlanner
from failure_aware_planning.lpa_star_planner import LPAStarPlanner
from failure_aware_planning.workspace_graph import LatticeGraph


class GraphPlannerNode(Node):
    def __init__(self):
        super().__init__('graph_planner_node')
        scene = load_scene(self.declare_parameter('scene_file', '').value)
        top = scene['scene']['table']['top_z']
        dp = self.declare_parameter
        self.res = dp('resolution', 0.02).value
        lo = dp('bounds_min', [0.04, -0.26, top + 0.03]).value
        hi = dp('bounds_max', [0.30, 0.26, top + 0.20]).value
        self.graph_kw = dict(bounds_min=lo, bounds_max=hi, resolution=self.res,
                             connectivity=dp('connectivity', 26).value,
                             base_xy=scene['scene']['robot_mount']['xyz'][:2],
                             r_min=dp('reach_r_min', 0.09).value, r_max=dp('reach_r_max', 0.26).value,
                             clearance=dp('clearance', 0.03).value)
        self.min_obstacle_conf = dp('min_obstacle_confidence', 0.3).value
        self.move_tol = dp('obstacle_move_tolerance', 0.01).value   # ignore jitter below this [m]
        self.lost_timeout = dp('obstacle_lost_timeout', 2.0).value  # keep LOST obstacles this long [s]
        self.goal_snap = dp('max_goal_snap', 0.03).value            # goal must be this close to a free vertex [m]
        self.start_snap = dp('max_start_snap', 0.06).value          # start may be inside fresh inflation [m]

        self.lock = threading.Lock()
        self.graph = LatticeGraph(**self.graph_kw)
        self.graph_astar = LatticeGraph(**self.graph_kw)             # mirror, cold cache
        self.lpa = LPAStarPlanner(self.graph)
        self.pending = set()          # vertices changed since the last LPA* request
        self.perceived = {}           # id -> (center, size, is_obstacle, stamp)
        self.extra_avoid = set()      # ids requested by the current goal
        self.last_route = []
        self.last_astar_route = []
        self.get_logger().info(f'lattice {self.graph.shape} ({self.graph.num_vertices()} vertices), '
                               f'res {self.res} m, clearance {self.graph.clearance} m')

        self.pub_markers = self.create_publisher(MarkerArray, '/graph_planner/markers', 1)
        self.create_subscription(PerceptionArray, '/perception/objects', self._on_perception, 5,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0, self._publish_markers)
        self._as = ActionServer(self, GraphPlan, '/graph_plan', execute_callback=self._execute,
                                goal_callback=lambda g: GoalResponse.ACCEPT,
                                cancel_callback=lambda g: CancelResponse.ACCEPT,
                                callback_group=ReentrantCallbackGroup())

    # ------------------------------------------------------------ obstacles
    def _wanted(self, oid, is_obstacle):
        return is_obstacle or oid in self.extra_avoid

    def _apply_obstacle(self, oid, center, size):
        ch = self.graph.set_obstacle(oid, center, size)
        self.graph_astar.set_obstacle(oid, center, size)
        self.pending |= ch

    def _remove_obstacle(self, oid):
        ch = self.graph.remove_obstacle(oid)
        self.graph_astar.remove_obstacle(oid)
        self.pending |= ch

    def _on_perception(self, msg: PerceptionArray):
        now = time.time()
        with self.lock:
            seen = set()
            for o in msg.objects:
                if o.detection_status == PerceptionObject.STATUS_HELD or o.confidence < self.min_obstacle_conf:
                    continue
                p = o.pose.pose.position
                c = np.array([p.x, p.y, p.z])
                s = np.array([o.dimensions.x, o.dimensions.y, o.dimensions.z])
                self.perceived[o.id] = (c, s, bool(o.is_obstacle), now)
                seen.add(o.id)
            self._sync_obstacles(now)

    def _sync_obstacles(self, now):
        """Make the graph obstacles match the perceived set (jitter-filtered)."""
        for oid, (c, s, is_obs, stamp) in list(self.perceived.items()):
            want = self._wanted(oid, is_obs) and (now - stamp) <= self.lost_timeout
            have = self.graph.obstacles.get(oid)
            if want:
                if have is None or np.linalg.norm(have.center - c) > self.move_tol or \
                        np.any(np.abs(have.size - s) > self.move_tol):
                    self._apply_obstacle(oid, c, s)
            elif have is not None:
                self._remove_obstacle(oid)
            if (now - stamp) > self.lost_timeout:
                self.perceived.pop(oid, None)

    # ------------------------------------------------------------ action
    def _execute(self, gh):
        goal: GraphPlan.Goal = gh.request
        res = GraphPlan.Result()
        algo = (goal.algorithm or 'lpastar').lower()
        with self.lock:
            self.extra_avoid = set(goal.avoid_obstacle_ids)
            self._sync_obstacles(time.time())
            start_p = np.array([goal.start_point.x, goal.start_point.y, goal.start_point.z])
            goal_p = np.array([goal.target_point.x, goal.target_point.y, goal.target_point.z])
            s = self.graph.snap(start_p, max_radius=4, max_dist=self.start_snap)
            t = self.graph.snap(goal_p, max_radius=2, max_dist=self.goal_snap)
            if s is None or t is None:
                res.success = False
                res.message = f'{"start" if s is None else "goal"} has no free lattice vertex nearby'
                gh.abort()
                return res
            if algo == 'astar':
                self.graph_astar._cost_cache.clear()          # a fresh search reuses nothing
                r = AStarPlanner(self.graph_astar).plan(s, t)
                rgraph = self.graph_astar
            else:
                algo = 'lpastar'
                r = self.lpa.plan(s, t, self.pending)
                self.pending = set()
                rgraph = self.graph
            if goal.compare_with_astar and algo != 'astar':
                self.graph_astar._cost_cache.clear()
                a = AStarPlanner(self.graph_astar).plan(s, t)
                res.astar_duration_ms = a.duration_ms
                res.astar_nodes_expanded = a.expanded
                res.astar_path_cost = a.cost if a.success else -1.0
                self.last_astar_route = self.graph_astar.path_points(a.path)
            if not r.success:
                res.success = False
                res.message = r.message
                res.nodes_expanded = r.expanded
                res.planning_duration_ms = r.duration_ms
                res.algorithm_used = algo
                gh.abort()
                return res
            pts = mb.attach_endpoints(rgraph, start_p, goal_p, rgraph.path_points(r.path))
            pts = mb.simplify(rgraph, pts)
        fb = GraphPlan.Feedback(current_nodes_expanded=r.expanded, current_f_score=float(r.cost))
        gh.publish_feedback(fb)
        q = quat_from_rpy(np.pi, 0.0, 0.0)
        res.waypoints = PoseArray()
        res.waypoints.header.frame_id = WORLD_FRAME
        res.waypoints.header.stamp = self.get_clock().now().to_msg()
        for p in pts:
            ps = Pose()
            ps.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            ps.orientation.x, ps.orientation.y, ps.orientation.z, ps.orientation.w = q
            res.waypoints.poses.append(ps)
        res.path_cost = float(r.cost)
        res.path_length = LatticeGraph.path_length(pts)
        res.nodes_expanded = r.expanded
        res.planning_duration_ms = r.duration_ms
        res.success = True
        res.message = f'{algo}: {len(r.path)} lattice vertices -> {len(pts)} waypoints'
        res.algorithm_used = algo
        res.reused_previous_search = r.reused
        res.vertices_updated = r.vertices_updated
        self.last_route = pts
        self.get_logger().info(f'{res.message}; cost {r.cost:.3f} m, {r.expanded} expanded, '
                               f'{r.duration_ms:.1f} ms, reused={r.reused}'
                               + (f' | A*: {res.astar_nodes_expanded} expanded, {res.astar_duration_ms:.1f} ms'
                                  if goal.compare_with_astar and algo != 'astar' else ''))
        gh.succeed()
        self._publish_markers()
        return res

    # ------------------------------------------------------------ markers
    def _line(self, mid, pts, rgba, ns, width=0.006):
        m = Marker(ns=ns, id=mid, type=Marker.LINE_STRIP, action=Marker.ADD)
        m.header.frame_id = WORLD_FRAME
        m.scale.x = width
        m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
        m.pose.orientation.w = 1.0
        m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
        return m

    def _publish_markers(self):
        ma = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = WORLD_FRAME
        ma.markers.append(clear)
        with self.lock:
            if len(self.last_route) > 1:
                ma.markers.append(self._line(0, self.last_route, (0.1, 0.9, 0.2, 0.9), 'route'))
            if len(self.last_astar_route) > 1:
                ma.markers.append(self._line(1, self.last_astar_route, (0.2, 0.4, 1.0, 0.6), 'astar_route', 0.003))
            for i, (oid, b) in enumerate(sorted(self.graph.obstacles.items())):
                m = Marker(ns='inflated_obstacles', id=i, type=Marker.CUBE, action=Marker.ADD)
                m.header.frame_id = WORLD_FRAME
                m.pose.position = Point(x=float(b.center[0]), y=float(b.center[1]), z=float(b.center[2]))
                m.pose.orientation.w = 1.0
                sz = b.size + 2 * self.graph.clearance
                m.scale.x, m.scale.y, m.scale.z = (float(v) for v in sz)
                m.color = ColorRGBA(r=1.0, g=0.4, b=0.0, a=0.25)
                ma.markers.append(m)
        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    n = GraphPlannerNode()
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
