"""Thin synchronous MoveIt 2 client (services/actions of move_group) for the supervisor.

Layers (kept separate on purpose):
  * cartesian_path()  - Cartesian manipulation planning along a graph route (compute_cartesian_path)
  * plan_to_joints()  - configuration-space planning (OMPL via /plan_kinematic_path)
  * ik()              - inverse kinematics (/compute_ik, collision aware)
  * TrajectoryExecutor (separate class) - execution through FollowJointTrajectory

All calls block the calling thread (the node must spin in another thread / executor).
"""
import math
import threading
import time

import numpy as np
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MotionPlanRequest, PlanningScene, RobotState, RobotTrajectory,
                             PlanningSceneComponents, MoveItErrorCodes)
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPlanningScene,
                             GetPositionIK, GetStateValidity)
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from failure_aware_core.common import ARM_JOINTS, PLANNING_GROUP, TCP_FRAME, WORLD_FRAME, quat_from_rpy

# conservative per-joint limits used for our own retiming (rad/s, rad/s^2); match joint_limits.yaml
VMAX = np.array([1.2, 1.2, 1.2, 1.5, 1.5, 1.5])
AMAX = np.array([2.0, 2.0, 2.0, 2.5, 2.5, 2.5])


def top_down_pose(x, y, z, yaw=0.0):
    """TCP pose with the suction axis (+z of suction_tcp) pointing straight down."""
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    q = quat_from_rpy(math.pi, 0.0, yaw)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
    return p


def _dur(t):
    return Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)) % 1000000000)


def retime(positions, speed_scale=0.5, t_min_seg=0.02):
    """Time-parameterise a joint path: velocity-limited segments, trapezoidal ramp at both ends,
    central-difference velocities (zero at the ends). Returns JointTrajectory points."""
    P = np.asarray(positions, float)
    if len(P) == 1:
        P = np.vstack([P, P])
    v = VMAX * max(min(speed_scale, 1.0), 0.05)
    a = AMAX * max(min(speed_scale, 1.0), 0.05)
    seg = np.diff(P, axis=0)
    dt = np.maximum(np.max(np.abs(seg) / v, axis=1), t_min_seg)
    # accelerate / decelerate over the first and last ~ v/a seconds
    total = np.sum(np.linalg.norm(seg, axis=1))
    ramp_len = float(np.max(v * v / (2 * a)))
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(seg, axis=1))])
    for i in range(len(dt)):
        s_mid = 0.5 * (cum[i] + cum[i + 1])
        d_edge = min(s_mid, total - s_mid)
        if ramp_len > 1e-6 and d_edge < ramp_len:
            f = max(math.sqrt(max(d_edge, 1e-4) / ramp_len), 0.25)
            dt[i] /= f
    t = np.concatenate([[0.0], np.cumsum(dt)])
    V = np.zeros_like(P)
    for i in range(1, len(P) - 1):
        V[i] = (P[i + 1] - P[i - 1]) / (t[i + 1] - t[i - 1])
    pts = []
    for i in range(len(P)):
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in P[i]]
        pt.velocities = [float(x) for x in V[i]]
        pt.time_from_start = _dur(float(t[i]))
        pts.append(pt)
    return pts


def scale_trajectory(jt: JointTrajectory, factor: float) -> JointTrajectory:
    """Slow down (factor > 1) a time-parameterised trajectory."""
    out = JointTrajectory()
    out.joint_names = list(jt.joint_names)
    for p in jt.points:
        q = JointTrajectoryPoint()
        q.positions = list(p.positions)
        q.velocities = [v / factor for v in p.velocities] if p.velocities else []
        t = (p.time_from_start.sec + p.time_from_start.nanosec * 1e-9) * factor
        q.time_from_start = _dur(t)
        out.points.append(q)
    return out


def reorder(jt: JointTrajectory) -> JointTrajectory:
    """Make sure joint order is ARM_JOINTS (MoveIt may return a different order)."""
    if list(jt.joint_names) == ARM_JOINTS:
        return jt
    idx = [list(jt.joint_names).index(j) for j in ARM_JOINTS]
    out = JointTrajectory()
    out.joint_names = list(ARM_JOINTS)
    for p in jt.points:
        q = JointTrajectoryPoint()
        q.positions = [p.positions[i] for i in idx]
        q.velocities = [p.velocities[i] for i in idx] if p.velocities else []
        q.time_from_start = p.time_from_start
        out.points.append(q)
    return out


class MoveItClient:
    def __init__(self, node, timeout=60.0):
        self.node = node
        self.log = node.get_logger()
        self.c_ik = node.create_client(GetPositionIK, '/compute_ik')
        self.c_cart = node.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.c_plan = node.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.c_valid = node.create_client(GetStateValidity, '/check_state_validity')
        self.c_apply = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.c_get = node.create_client(GetPlanningScene, '/get_planning_scene')
        self.timeout = timeout

    def wait_ready(self, timeout=120.0):
        t0 = time.time()
        for c in (self.c_ik, self.c_cart, self.c_plan, self.c_valid, self.c_apply):
            if not c.wait_for_service(timeout_sec=max(1.0, timeout - (time.time() - t0))):
                return False
        return True

    def _call(self, client, req, timeout=None):
        fut = client.call_async(req)
        ev = threading.Event()
        fut.add_done_callback(lambda f: ev.set())
        if not ev.wait(timeout or self.timeout):
            self.log.error(f'service {client.srv_name} timed out')
            return None
        return fut.result()

    @staticmethod
    def robot_state(joints):
        rs = RobotState()
        rs.joint_state = JointState(name=list(ARM_JOINTS), position=[float(q) for q in joints])
        rs.is_diff = True
        return rs

    # ---------------------------------------------------------------- IK
    def ik(self, pose: Pose, seed, avoid_collisions=True, timeout=0.3, attempts=6):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = PLANNING_GROUP
        r.ik_link_name = TCP_FRAME
        r.avoid_collisions = avoid_collisions
        r.pose_stamped = PoseStamped(pose=pose)
        r.pose_stamped.header.frame_id = WORLD_FRAME
        r.timeout = _dur(timeout)
        seeds = [np.asarray(seed, float)]
        rng = np.random.default_rng(0)
        for _ in range(attempts - 1):
            seeds.append(np.asarray(seed, float) + rng.normal(0, 0.6, 6))
        for s in seeds:
            r.robot_state = self.robot_state(s)
            res = self._call(self.c_ik, req, 5.0)
            if res is not None and res.error_code.val == MoveItErrorCodes.SUCCESS:
                js = res.solution.joint_state
                d = dict(zip(js.name, js.position))
                return [d[j] for j in ARM_JOINTS]
        return None

    # ---------------------------------------------------------------- Cartesian
    def cartesian_path(self, start_joints, waypoints, max_step=0.006, avoid_collisions=True,
                       speed_scale=0.5):
        """Returns (JointTrajectory, fraction)."""
        req = GetCartesianPath.Request()
        req.header.frame_id = WORLD_FRAME
        req.start_state = self.robot_state(start_joints)
        req.group_name = PLANNING_GROUP
        req.link_name = TCP_FRAME
        req.waypoints = list(waypoints)
        req.max_step = max_step
        req.jump_threshold = 4.0
        req.avoid_collisions = avoid_collisions
        res = self._call(self.c_cart, req, 20.0)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS or not res.solution.joint_trajectory.points:
            return None, 0.0
        jt = reorder(res.solution.joint_trajectory)
        P = [start_joints] + [p.positions for p in jt.points]
        out = JointTrajectory(joint_names=list(ARM_JOINTS))
        out.points = retime(P, speed_scale)
        return out, float(res.fraction)

    # ---------------------------------------------------------------- OMPL
    def plan_to_joints(self, start_joints, goal_joints, speed_scale=0.5, planning_time=3.0,
                       attempts=3, tol=0.01):
        req = GetMotionPlan.Request()
        m: MotionPlanRequest = req.motion_plan_request
        m.group_name = PLANNING_GROUP
        m.pipeline_id = 'ompl'
        m.planner_id = 'RRTConnectkConfigDefault'
        m.num_planning_attempts = attempts
        m.allowed_planning_time = planning_time
        m.max_velocity_scaling_factor = speed_scale
        m.max_acceleration_scaling_factor = speed_scale
        m.start_state = self.robot_state(start_joints)
        c = Constraints()
        for j, q in zip(ARM_JOINTS, goal_joints):
            c.joint_constraints.append(JointConstraint(joint_name=j, position=float(q),
                                                       tolerance_above=tol, tolerance_below=tol, weight=1.0))
        m.goal_constraints = [c]
        res = self._call(self.c_plan, req, planning_time * attempts + 10.0)
        if res is None or res.motion_plan_response.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        jt = reorder(res.motion_plan_response.trajectory.joint_trajectory)
        if not jt.points:
            return None
        ts = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in jt.points]
        if any(b <= a for a, b in zip(ts, ts[1:])):
            # planner returned an un-timed path (adapter missing) -> the JTC would reject it
            self.log.warn('OMPL trajectory not time-parameterised; retiming locally')
            P = [start_joints] + [p.positions for p in jt.points]
            jt = JointTrajectory(joint_names=list(ARM_JOINTS))
            jt.points = retime(P, speed_scale)
        return jt

    # ---------------------------------------------------------------- validity / scene
    def state_valid(self, joints):
        req = GetStateValidity.Request()
        req.robot_state = self.robot_state(joints)
        req.group_name = PLANNING_GROUP
        res = self._call(self.c_valid, req, 5.0)
        if res is None:
            return True, ''
        names = ','.join(sorted({c.contact_body_1 + '/' + c.contact_body_2 for c in res.contacts}))
        return bool(res.valid), names

    def apply_scene(self, scene: PlanningScene):
        scene.is_diff = True
        scene.robot_state.is_diff = True
        res = self._call(self.c_apply, ApplyPlanningScene.Request(scene=scene), 10.0)
        return bool(res and res.success)

    def attach_object(self, obj_id, shape, size, tcp_offset_z):
        """Attach object to the TCP in the planning scene (object hangs below the suction cup)."""
        aco = AttachedCollisionObject()
        aco.link_name = TCP_FRAME
        aco.touch_links = ['suction_tcp', 'pump_head', 'joint6_flange', 'joint6']
        co = aco.object
        co.id = obj_id
        co.header.frame_id = TCP_FRAME
        prim = SolidPrimitive()
        if shape == 'cylinder':
            prim.type = SolidPrimitive.CYLINDER
            prim.dimensions = [float(size[2]), float(size[0]) / 2]
        else:
            prim.type = SolidPrimitive.BOX
            prim.dimensions = [float(s) for s in size]
        p = Pose()
        p.position.z = float(tcp_offset_z)
        p.orientation.w = 1.0
        co.primitives = [prim]
        co.primitive_poses = [p]
        co.operation = CollisionObject.ADD
        ps = PlanningScene()
        ps.robot_state.attached_collision_objects = [aco]
        rm = CollisionObject(id=obj_id, operation=CollisionObject.REMOVE)
        rm.header.frame_id = WORLD_FRAME
        ps.world.collision_objects = [rm]
        return self.apply_scene(ps)

    def detach_object(self, obj_id):
        aco = AttachedCollisionObject()
        aco.link_name = TCP_FRAME
        aco.object.id = obj_id
        aco.object.operation = CollisionObject.REMOVE
        ps = PlanningScene()
        ps.robot_state.attached_collision_objects = [aco]
        rm = CollisionObject(id=obj_id, operation=CollisionObject.REMOVE)
        rm.header.frame_id = WORLD_FRAME
        ps.world.collision_objects = [rm]
        return self.apply_scene(ps)

    def allow_collision(self, obj_id, links, allow=True):
        """Allow contact between an object and the suction links (needed for the final approach)."""
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        res = self._call(self.c_get, req, 5.0)
        if res is None:
            return False
        acm = res.scene.allowed_collision_matrix
        names = list(acm.entry_names)
        for n in [obj_id] + list(links):
            if n not in names:
                names.append(n)
                for e in acm.entry_values:
                    e.enabled.append(False)
                from moveit_msgs.msg import AllowedCollisionEntry
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(names)))
        for e in acm.entry_values:
            while len(e.enabled) < len(names):
                e.enabled.append(False)
        i = names.index(obj_id)
        for l in links:
            j = names.index(l)
            acm.entry_values[i].enabled[j] = allow
            acm.entry_values[j].enabled[i] = allow
        acm.entry_names = names
        ps = PlanningScene()
        ps.allowed_collision_matrix = acm
        return self.apply_scene(ps)
