#!/usr/bin/env python3
"""Central supervisor: task state machine, pick-and-place pipeline, recovery execution.

  action /execute_manipulation  ExecuteManipulation (one task at a time; a second goal is rejected)
  sub    /perception/objects, /joint_states, /recovery/directive, TF world<-suction_tcp
  pub    /system_state (5 Hz, latched)          /supervisor/active_trajectory   /supervisor/active_route
         /recovery/report                       /supervisor/events (JSON)       /supervisor/markers
         /failure_event (EXECUTION_ANOMALY: planning / controller failures the monitors cannot see)
  uses   /graph_plan (GraphPlan), MoveIt (/compute_ik, /compute_cartesian_path, /plan_kinematic_path,
         /apply_planning_scene), /arm_group_controller/follow_joint_trajectory, /gripper/suction,
         /check_trajectory_safety

Phases: perceive -> pre_grasp -> approach -> grasp -> lift -> transport -> place -> release -> retreat -> home
Failures handled: TRAJECTORY_DEVIATION (REPLAN_FROM_CURRENT, half speed from the 2nd try) and
DYNAMIC_OBSTACLE (REPLAN_FROM_CURRENT with LPA* repair, then WAIT_AND_RETRY), plus EXECUTION_ANOMALY as a
safety net (e.g. a re-planned motion rejected by /check_trajectory_safety).
Only this node commands the arm (single worker thread) -> no conflicting commands. Detected failures arrive
as RecoveryDirectives; `stop_immediately` cancels the active controller goal. After a directive the
pipeline resumes at the phase the directive implies, always re-planning from the MEASURED robot state and
the FRESHEST perception (a stale target pose is never executed).
"""
import collections
import json
import math
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, PoseArray
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker, MarkerArray

from failure_aware_core import fsm
from failure_aware_core.common import (ARM_JOINTS, FAILURE_NAMES, TCP_FRAME, WORLD_FRAME, IdGen, load_scene,
                                       stamp_to_sec, transform_to_matrix)
from failure_aware_core.events import EVENT_QOS, STATE_QOS, EventPublisher
from failure_aware_core.moveit_client import MoveItClient, scale_trajectory, top_down_pose
from failure_aware_core.planning_scene import SceneSync
from failure_aware_interfaces.action import ExecuteManipulation, GraphPlan
from failure_aware_interfaces.msg import FailureEvent, PerceptionArray, PerceptionObject, RecoveryDirective, SystemState
from failure_aware_interfaces.srv import CheckTrajectorySafety

PHASES = ['perceive', 'pre_grasp', 'approach', 'grasp', 'lift', 'transport', 'place', 'release', 'retreat', 'home']
ACT = {0: 'NONE', 1: 'REPLAN_FROM_CURRENT', 4: 'SAFE_ABORT', 5: 'WAIT_AND_RETRY'}
GRASPABLE = ('cube', 'cylinder', 'block', 'plate')
CUP_LINKS = ['pump_head', 'joint6_flange', 'suction_tcp']


def densify(points, max_seg=0.03):
    out = [np.asarray(points[0], float)]
    for a, b in zip(points, points[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        k = max(int(math.ceil(np.linalg.norm(b - a) / max_seg)), 1)
        out += [a + (b - a) * (j / k) for j in range(1, k + 1)]
    return out


class Interrupted(Exception):
    pass


class PhaseFailed(Exception):
    def __init__(self, kind, detail=''):
        super().__init__(f'{kind}: {detail}')
        self.kind, self.detail = kind, detail


class Abort(Exception):
    pass


class Supervisor(Node):
    def __init__(self):
        super().__init__('supervisor_node')
        dp = self.declare_parameter
        self.scene = load_scene(dp('scene_file', '').value)
        sc = self.scene['scene']
        self.TZ = sc['table']['top_z']
        self.objs_cfg = {o['id']: o for o in self.scene['objects']}
        self.transit_h = dp('transit_height', 0.09).value             # TCP height above the table in transit
        self.speed = dp('speed_scale', 0.5).value
        self.approach_speed = dp('approach_speed_scale', 0.25).value
        self.home = list(dp('home_joints', [float(v) for v in sc['home_joints']]).value)
        self.tray = sc['place_tray']
        self.planner = dp('planner_algorithm', 'lpastar').value
        self.compare_astar = dp('compare_with_astar', True).value
        self.directive_wait = dp('directive_wait_s', 6.0).value
        self.task_timeout = dp('task_timeout_s', 900.0).value
        self.check_safety = dp('check_trajectory_safety', True).value
        urdf = dp('robot_description', '').value
        from failure_aware_core.kinematics import ChainFK
        self.fk = ChainFK(urdf, WORLD_FRAME, TCP_FRAME) if urdf else None

        self.cb = ReentrantCallbackGroup()
        self.lock = threading.RLock()
        self.scene_lock = threading.RLock()     # serialises planning-scene sync with attach / detach
        self.sm = fsm.StateMachine(on_change=self._on_state_change)
        self.mc = MoveItClient(self)
        self.sync = SceneSync(self.mc, self.scene)
        self.events = EventPublisher(self, source='supervisor')
        self.task_ids = IdGen('task')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.js = {}
        self.objects = {}
        self.obj_frame = 0
        self.directives = collections.deque()
        self.interrupt = threading.Event()
        self.goal_handle = None          # active FollowJointTrajectory goal
        self.busy = False
        self._reset_task_vars()

        latched = STATE_QOS
        self.pub_state = self.create_publisher(SystemState, '/system_state', latched)
        self.pub_traj = self.create_publisher(JointTrajectory, '/supervisor/active_trajectory', 5)
        self.pub_route = self.create_publisher(PoseArray, '/supervisor/active_route', 5)
        self.pub_report = self.create_publisher(FailureEvent, '/recovery/report', EVENT_QOS)
        self.pub_events = self.create_publisher(String, '/supervisor/events', 50)
        self.pub_mk = self.create_publisher(MarkerArray, '/supervisor/markers', 5)
        self.create_subscription(JointState, '/joint_states', self._on_js, 20, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(PerceptionArray, '/perception/objects', self._on_objs, 5,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(RecoveryDirective, '/recovery/directive', self._on_directive, EVENT_QOS,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.ac = ActionClient(self, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory',
                               callback_group=self.cb)
        self.gp = ActionClient(self, GraphPlan, '/graph_plan', callback_group=self.cb)
        self.c_suction = self.create_client(SetBool, '/gripper/suction', callback_group=self.cb)
        self.c_safety = self.create_client(CheckTrajectorySafety, '/check_trajectory_safety', callback_group=self.cb)
        self.create_timer(0.2, self._publish_state, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0, self._scene_tick, callback_group=MutuallyExclusiveCallbackGroup())
        self._as = ActionServer(self, ExecuteManipulation, '/execute_manipulation', execute_callback=self._execute,
                                goal_callback=self._on_goal, cancel_callback=lambda g: CancelResponse.ACCEPT,
                                callback_group=self.cb)
        self.get_logger().info('supervisor ready: /execute_manipulation')

    # ================================================================ bookkeeping
    def _reset_task_vars(self):
        self.task_id = ''
        self.phase = ''
        self.target = ''
        self.target_pos = None
        self.target_size = None
        self.held = ''
        self.active_event = ''
        self.active_failure = 0
        self.failures = 0
        self.recoveries = 0
        self.replans = 0
        self.path_len = 0.0
        self.speed_factor = 1.0
        self.allow_alternative = False
        self.history = []
        self.routes = []                 # (kind, points) for markers
        self.recovery_events = []        # event ids awaiting a successful phase
        self.recovery_until = -1         # recovery counts as successful once this phase index is passed
        self.status_msg = ''
        self.excluded = set()
        self._reach_cache = {}

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _log(self, name, /, **kw):
        e = {'t': round(self._now(), 3), 'log': name, 'state': fsm.NAMES[self.sm.state], 'phase': self.phase, **kw}
        self.history.append(e)
        self.pub_events.publish(String(data=json.dumps(e)))
        return e

    def _on_state_change(self, old, new, note):
        self.get_logger().info(f'[{fsm.NAMES[old]} -> {fsm.NAMES[new]}] {note}')
        self._log('state', frm=fsm.NAMES[old], to=fsm.NAMES[new], note=note)
        self._publish_state()

    def _go(self, s, note=''):
        if self.sm.state != s or s == fsm.EXECUTING:
            self.sm.go(s, self._now(), note, strict=False) or self.get_logger().error(
                f'rejected transition {fsm.NAMES[self.sm.state]} -> {fsm.NAMES[s]} ({note})')

    def _publish_state(self):
        m = SystemState()
        m.stamp = self.get_clock().now().to_msg()
        m.current_state = self.sm.state
        m.active_failure_type = self.active_failure
        m.replan_attempt_count = self.replans
        m.status_message = self.status_msg
        m.task_id, m.phase, m.target_object_id, m.held_object_id = self.task_id, self.phase, self.target, self.held
        m.active_event_id, m.failure_count, m.recovery_count = self.active_event, self.failures, self.recoveries
        self.pub_state.publish(m)

    # ================================================================ inputs
    def _on_js(self, m):
        for n, p in zip(m.name, m.position):
            self.js[n] = p

    def _on_objs(self, m):
        with self.lock:
            self.objects = {o.id: o for o in m.objects}
            self.obj_frame += 1

    def _on_directive(self, d: RecoveryDirective):
        try:
            self._on_directive_impl(d)
        except Exception as e:  # noqa: BLE001
            import traceback
            self.get_logger().error(f'directive callback error: {e!r}\n{traceback.format_exc()}')
            self.directives.append(d)
            self.interrupt.set()

    def _on_directive_impl(self, d: RecoveryDirective):
        if not self.sm.active():
            return
        if d.stop_immediately or d.action == 4:
            self.interrupt.set()          # set BEFORE the directive is visible (worker clears it after consuming)
        self.directives.append(d)
        self.failures += 1
        self.active_event = d.event_id
        self.active_failure = d.failure_type
        self._log('directive', event=d.event_id, failure=FAILURE_NAMES.get(d.failure_type), action=ACT[d.action],
                  attempt=d.attempt, stop=d.stop_immediately, reason=d.reason)
        self.get_logger().warn(f'directive {ACT[d.action]} for {d.event_id} ({FAILURE_NAMES.get(d.failure_type)}): '
                               f'{d.reason}')

    def _scene_tick(self):
        if not self.mc.c_apply.service_is_ready():
            return
        try:
            with self.scene_lock:
                self.sync.ensure_static()
                with self.lock:
                    objs = list(self.objects.values())
                self.sync.update(objs, skip={self.held} if self.held else set())
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'planning scene sync: {e}', throttle_duration_sec=10.0)

    def joints(self):
        return [self.js[j] for j in ARM_JOINTS]

    def tcp(self):
        return transform_to_matrix(self.tf.lookup_transform(WORLD_FRAME, TCP_FRAME, rclpy.time.Time()).transform)

    def obj(self, oid):
        with self.lock:
            return self.objects.get(oid)

    @staticmethod
    def pos(o):
        p = o.pose.pose.position
        return np.array([p.x, p.y, p.z])

    def sleep(self, s):
        """Sleep in SIMULATION time (the sim may run slower than real time); interruptible."""
        t_end = self._now() + s
        while self._now() < t_end:
            time.sleep(0.02)

    def _wait_future(self, f, timeout, what):
        t0 = time.time()
        while not f.done():
            if time.time() - t0 > timeout:
                raise PhaseFailed('TIMEOUT', what)
            time.sleep(0.01)
        return f.result()

    def _report(self, event_id, status, note=''):
        r = FailureEvent()
        r.stamp = self.get_clock().now().to_msg()
        r.event_id, r.recovery_status, r.source, r.description = event_id, status, 'supervisor', note
        self.pub_report.publish(r)

    # ================================================================ action
    def _on_goal(self, goal):
        if self.busy:
            self.get_logger().warn('goal rejected: a task is already running')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        self.busy = True
        g: ExecuteManipulation.Goal = gh.request
        self._reset_task_vars()
        self.directives.clear()
        self.interrupt.clear()
        self.task_id = self.task_ids()
        self.target = g.target_id
        # '' or 'any': pick the first available object (alternatives allowed);
        # a specific id is honoured -- if it disappears the task reports it unavailable (never a stale grasp)
        self.allow_alternative = g.target_id in ('', 'any')
        if self.target == 'any':
            self.target = ''
        if g.planner_algorithm:
            self.planner = g.planner_algorithm
        p = g.place_pose.position
        self.place_xy = (np.array([p.x, p.y]) if (p.x, p.y) != (0.0, 0.0) else np.array(self.tray['center'], float))
        t0 = self._now()
        self._clean_planning_scene()
        self._log('task_start', task=self.task_id, target=self.target, place=self.place_xy.round(3).tolist())
        self.get_logger().info(f'=== {self.task_id}: pick "{self.target or "any"}" -> place at {self.place_xy.round(3)}')
        res = ExecuteManipulation.Result()
        ok, msg = False, ''
        try:
            self._go(fsm.PERCEPTION, 'task start')
            ok, msg = self._run(gh, t0)
        except Abort as e:
            msg = f'ABORTED: {e}'
        except Exception as e:  # noqa: BLE001
            import traceback
            self.get_logger().error(f'supervisor exception: {e!r}\n{traceback.format_exc()}')
            msg = f'ABORTED (internal error): {e!r}'
            try:
                self._safe_stop()
            except Exception:  # noqa: BLE001
                pass
        for eid in self.recovery_events:
            self._report(eid, FailureEvent.RECOVERY_SUCCEEDED if ok else FailureEvent.RECOVERY_ABORTED)
        final = fsm.COMPLETED if ok else fsm.ABORTED
        if not self.sm.can(final):
            self._go(fsm.SAFE_STOP if not ok else fsm.EXECUTING, 'finalising')
        self._go(final, msg)
        self.status_msg = msg
        res.success, res.final_state, res.message = ok, self.sm.state, msg
        res.total_replans, res.total_time_s, res.path_length_m = self.replans, self._now() - t0, self.path_len
        res.failures_detected, res.recoveries_succeeded = self.failures, self.recoveries
        self._log('task_end', success=ok, message=msg, time_s=round(res.total_time_s, 2), failures=self.failures,
                  recoveries=self.recoveries, replans=self.replans)
        self.get_logger().info(f'=== {self.task_id} {"COMPLETED" if ok else "ABORTED"} in {res.total_time_s:.1f} s: {msg} '
                               f'(failures {self.failures}, recoveries {self.recoveries}, replans {self.replans})')
        (gh.succeed if ok else gh.abort)()
        if not self.held:
            self._clean_planning_scene()
        self._publish_state()
        self.sleep(0.5)
        self._go(fsm.IDLE, 'ready')
        self.phase, self.target = '', ''
        self.busy = False
        return res

    def _clean_planning_scene(self):
        """A previous task may have ended while holding (abort): its MoveIt attachment would otherwise make a
        phantom object hang under the cup in every later plan. Detach everything, revoke cup contact allowances
        and let the scene sync re-add all objects from fresh perception."""
        try:
            with self.scene_lock:
                for oid in self.objs_cfg:
                    self.mc.detach_object(oid)
                    self.mc.allow_collision(oid, CUP_LINKS, False)
                self.sync.known.clear()
            self._scene_tick()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'planning scene cleanup: {e}')

    def _feedback(self, gh, i):
        fb = ExecuteManipulation.Feedback(current_state=self.sm.state, execution_progress=i / len(PHASES),
                                          status_detail=f'{self.phase}')
        gh.publish_feedback(fb)

    # ================================================================ main loop
    def _run(self, gh, t0):
        i = 0
        while i < len(PHASES):
            if gh.is_cancel_requested:
                self._safe_stop()
                raise Abort('cancelled by client')
            if self._now() - t0 > self.task_timeout:
                self._safe_stop()
                raise Abort(f'task timeout {self.task_timeout} s')
            # directives that arrived between phases (no stop requested)
            if self.directives:
                i = self._handle_directives(i)
                continue
            self.phase = PHASES[i]
            self._feedback(gh, i)
            try:
                getattr(self, '_ph_' + self.phase)()
                if self.directives and any(d.stop_immediately or d.action == 4 for d in self.directives):
                    raise Interrupted()
                i += 1
                if self.recovery_events and i > self.recovery_until:
                    for eid in self.recovery_events:
                        self._report(eid, FailureEvent.RECOVERY_SUCCEEDED, f'resumed through {self.phase}')
                        self.recoveries += 1
                        self._log('recovered', event=eid, phase=self.phase)
                    self.recovery_events = []
                    self.recovery_until = -1
                    self.active_event, self.active_failure = '', 0
            except Interrupted:
                self._log('interrupted', phase=self.phase)
                i = self._handle_directives(i, wait=True)
            except PhaseFailed as e:
                self._log('phase_failed', phase=self.phase, kind=e.kind, detail=e.detail)
                self.get_logger().warn(f'phase {self.phase} failed: {e}')
                i = self._handle_directives(i, wait=True, failure=e)
        return True, f'{self.target} placed at {self.place_xy.round(3).tolist()}'

    # ================================================================ recovery
    def _wait_directive(self, timeout):
        t_end = time.time() + timeout
        while time.time() < t_end:
            if self.directives:
                return True
            time.sleep(0.05)
        return bool(self.directives)

    def _handle_directives(self, i, wait=False, failure=None):
        self.interrupt.clear()
        self._cancel_motion()
        if failure is not None and self.recovery_events:
            # the phase failed AGAIN after a recovery: that recovery did not work -> close it as FAILED
            # (also lets the recovery manager accept the new failure instead of treating it as a duplicate)
            for eid in self.recovery_events:
                self._report(eid, FailureEvent.RECOVERY_FAILED, f'phase {self.phase} failed again: {failure}')
            self._log('recovery_failed', events=list(self.recovery_events), failure=str(failure))
            self.recovery_events = []
            self.recovery_until = -1
        if wait and not self._wait_directive(self.directive_wait):
            # nobody else detected anything: report the failure ourselves so the recovery manager decides
            kind = failure.kind if failure else 'EXECUTION_INTERRUPTED'
            kind = {'TIMEOUT': 'COMMUNICATION_TIMEOUT', 'NO_ROUTE': 'PLANNING_FAILURE', 'NO_IK': 'PLANNING_FAILURE',
                    'NO_PLAN': 'PLANNING_FAILURE', 'CONTROLLER': 'CONTROLLER_FAILURE'}.get(kind, kind)
            self.events.publish(FailureEvent.TYPE_EXECUTION_ANOMALY, FailureEvent.SEVERITY_ERROR, self.phase,
                                description=f'{kind}: {failure.detail if failure else ""} (phase {self.phase})',
                                location=self.tcp()[:3, 3])
            if not self._wait_directive(self.directive_wait):
                self._safe_stop()
                raise Abort(f'no recovery directive for failure in phase {self.phase} ({failure})')
        ds = list(self.directives)
        self.directives.clear()
        self.interrupt.clear()          # consumed: a stop request that arrived while waiting is handled here
        # strongest action wins when several directives are pending (e.g. deviation and obstacle together)
        rank = {4: 3, 1: 2, 5: 1, 0: 0}
        d = max(ds, key=lambda x: rank[x.action])
        for x in ds:
            self._report(x.event_id, FailureEvent.RECOVERY_IN_PROGRESS, f'handled by {ACT[d.action]}')
        self._go(fsm.FAILURE, f'{FAILURE_NAMES.get(d.failure_type)} ({d.event_id})')
        self._go(fsm.RECOVERY, f'{ACT[d.action]}: {d.reason}')
        self._log('recovery', action=ACT[d.action], events=[x.event_id for x in ds])
        if d.action == 4:
            for x in ds:
                self._report(x.event_id, FailureEvent.RECOVERY_ABORTED, d.reason)
            self._safe_stop()
            raise Abort(d.reason)
        if d.wait_s > 0:
            self.sleep(d.wait_s)
        self.recovery_events.extend(x.event_id for x in ds)
        self.recovery_until = max(self.recovery_until, min(i, len(PHASES) - 1))
        self.replans += 1
        if d.action == 1:          # REPLAN_FROM_CURRENT
            if d.failure_type == FailureEvent.TYPE_TRAJECTORY_DEVIATION and d.attempt >= 2:
                self.speed_factor = 0.5                      # repeated deviation: re-plan at half speed
            self._go(fsm.REPLANNING, 'replan from the measured state')
            return self._resume_index(i)
        if d.action == 5:          # WAIT_AND_RETRY
            self._go(fsm.REPLANNING, 'retry after waiting')
            return self._resume_index(i)
        return i

    def _resume_index(self, i):
        """Phase to resume after an interruption: re-run the interrupted phase from the current state, but a
        descent with an object-dependent goal restarts at its pre-pose."""
        ph = PHASES[min(i, len(PHASES) - 1)]
        if ph in ('approach', 'grasp'):
            self._safe_up()
            return PHASES.index('pre_grasp')
        if ph in ('place',):
            self._safe_up()
            return PHASES.index('transport')
        return i

    def _cancel_motion(self):
        self.pub_traj.publish(JointTrajectory())
        self.pub_route.publish(PoseArray())
        gh = self.goal_handle
        if gh is not None:
            try:
                f = gh.cancel_goal_async()
                self._wait_future(f, 5.0, 'cancel trajectory')
            except Exception:  # noqa: BLE001
                pass
            self.goal_handle = None
        self.pub_traj.publish(JointTrajectory())
        self.pub_route.publish(PoseArray())

    def _safe_stop(self):
        self._cancel_motion()
        if self.sm.can(fsm.SAFE_STOP):
            self._go(fsm.SAFE_STOP, 'safe stop')
        try:
            self._safe_up()
            if not self.held:
                self._suction(False)
            self._move_joints(self.home, 'home (abort)')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'safe stop motion failed ({e}); robot holds position')

    # ================================================================ perception helpers
    def _fresh(self, n=2, timeout=10.0):
        with self.lock:
            f0 = self.obj_frame
        t_end = time.time() + timeout
        while time.time() < t_end:
            with self.lock:
                if self.obj_frame >= f0 + n:
                    return True
            time.sleep(0.05)
        return False

    def _acquire_target(self, fresh=False, timeout=10.0):
        """Target pose ONLY from fresh perception; chooses an alternative object if allowed."""
        if fresh:
            self._fresh(3)
        t_end = time.time() + timeout
        while time.time() < t_end:
            cands = [self.target] if self.target else []
            if self.allow_alternative or not self.target:
                cands += [k for k in self.objs_cfg if k not in cands and k not in self.excluded]
            for oid in cands:
                o = self.obj(oid)
                if o is not None and o.detection_status == PerceptionObject.STATUS_TRACKED and \
                        o.object_class in GRASPABLE and o.confidence > 0.3 and \
                        self._reachable(self.pos(o), o.dimensions.z):
                    if oid != self.target:
                        self._log('target_selected', target=oid, previous=self.target)
                        self.get_logger().warn(f'target -> {oid} (previous "{self.target}" unavailable)')
                        self.target = oid
                    self.target_pos = self.pos(o)
                    self.target_size = np.array([o.dimensions.x, o.dimensions.y, o.dimensions.z])
                    self.status_msg = f'target {oid} at {np.round(self.target_pos, 3).tolist()}'
                    return
            time.sleep(0.2)
        unavailable = self.target or 'any graspable object'
        o = self.obj(self.target) if self.target else None
        if o is not None and o.detection_status == PerceptionObject.STATUS_TRACKED:
            raise Abort(f'target {unavailable} unavailable (perceived at '
                        f'{np.round(self.pos(o), 3).tolist()} but not reachable)')
        raise Abort(f'target {unavailable} unavailable (not perceived)')

    def _reachable(self, p, h=0.03):
        """Annulus pre-check, then IK for BOTH the grasp pose (cup on the top face) and the pre-grasp pose."""
        r = float(np.linalg.norm(np.asarray(p[:2]) - np.array(self.scene['scene']['robot_mount']['xyz'][:2])))
        if not 0.08 <= r <= 0.27:
            return False
        key = (round(float(p[0]), 3), round(float(p[1]), 3), round(float(h), 3))
        if key in self._reach_cache:
            return self._reach_cache[key]
        seed = self.joints()
        # the grasp pose touches the target by design -> no collision check against it here (the descent itself is
        # collision-checked by the Cartesian planner with the cup/target contact allowed)
        q1 = self.mc.ik(top_down_pose(p[0], p[1], p[2] + h / 2 + 0.002), seed, avoid_collisions=False, attempts=4)
        q2 = self.mc.ik(top_down_pose(p[0], p[1], self.TZ + self.transit_h), q1 or seed, attempts=4) if q1 else None
        ok = q1 is not None and q2 is not None
        self._reach_cache[key] = ok
        if not ok:
            self._log('unreachable', position=[round(float(v), 3) for v in p])
            self.get_logger().warn(f'object at {np.round(p, 3).tolist()} is not reachable top-down (IK)')
        return ok

    # ================================================================ motion primitives
    def _move_joints(self, q, what):
        jt = self.mc.plan_to_joints(self.joints(), q, speed_scale=self.speed * self.speed_factor)
        if jt is None:
            raise PhaseFailed('NO_PLAN', f'OMPL failed for {what}')
        self._execute_traj(jt, None, what)

    def _cartesian(self, pts, what, speed):
        poses = [top_down_pose(p[0], p[1], p[2]) for p in pts]
        jt, frac = self.mc.cartesian_path(self.joints(), poses, speed_scale=speed)
        if jt is None or frac < 0.98:
            raise PhaseFailed('NO_PLAN', f'Cartesian path for {what} only {frac * 100:.0f} %')
        self._execute_traj(jt, [self.tcp()[:3, 3]] + [np.asarray(p) for p in pts], what)

    def _safe_up(self):
        T = self.tcp()
        p = T[:3, 3]
        z = self.TZ + self.transit_h
        if p[2] < z - 0.01 and T[2, 2] < -0.9:
            try:
                self._cartesian([(p[0], p[1], z)], 'retreat up', self.approach_speed)
            except PhaseFailed:
                q = self.mc.ik(top_down_pose(p[0], p[1], z), self.joints())
                if q:
                    self._move_joints(q, 'retreat up (OMPL)')

    def _route(self, goal):
        """Graph route from the current TCP to `goal` (both top-down). Returns waypoints or None."""
        if not self.gp.wait_for_server(timeout_sec=2.0):
            return None
        start = self.tcp()[:3, 3]
        g = GraphPlan.Goal(start_point=Point(x=float(start[0]), y=float(start[1]), z=float(start[2])),
                           target_point=Point(x=float(goal[0]), y=float(goal[1]), z=float(goal[2])),
                           algorithm=self.planner, compare_with_astar=self.compare_astar)
        gh = self._wait_future(self.gp.send_goal_async(g), 10.0, 'graph plan goal')
        if not gh.accepted:
            return None
        r = self._wait_future(gh.get_result_async(), 30.0, 'graph plan result').result
        self._log('graph_plan', ok=r.success, algo=r.algorithm_used, cost=round(r.path_cost, 4),
                  length=round(r.path_length, 4), expanded=r.nodes_expanded, ms=round(r.planning_duration_ms, 2),
                  reused=r.reused_previous_search, updated=r.vertices_updated, astar_expanded=r.astar_nodes_expanded,
                  astar_ms=round(r.astar_duration_ms, 2), astar_cost=round(r.astar_path_cost, 4), msg=r.message)
        if not r.success:
            return None
        return [np.array([p.position.x, p.position.y, p.position.z]) for p in r.waypoints.poses]

    def _move_to(self, goal, what, seed=None):
        """Transit move: graph route (A*/LPA*) -> Cartesian path; fallback OMPL to IK(goal)."""
        self._go(fsm.PLANNING, f'plan {what}')
        T = self.tcp()
        top_down = T[2, 2] < -0.95
        jt, route = None, None
        if top_down:
            route = self._route(goal)
            if route is not None:
                pts = densify(route, 0.03)[1:]
                poses = [top_down_pose(p[0], p[1], p[2]) for p in pts]
                jt, frac = self.mc.cartesian_path(self.joints(), poses, speed_scale=self.speed * self.speed_factor)
                if jt is None or frac < 0.98:
                    self._log('cartesian_fallback', what=what, fraction=round(frac, 3))
                    jt = None
            else:
                self._log('no_route', what=what)
        if jt is None:
            q = self.mc.ik(top_down_pose(*goal), seed if seed is not None else self.joints())
            if q is None:
                raise PhaseFailed('NO_IK', f'no IK for {what} at {np.round(goal, 3).tolist()}')
            jt = self.mc.plan_to_joints(self.joints(), q, speed_scale=self.speed * self.speed_factor)
            if jt is None:
                raise PhaseFailed('NO_PLAN', f'no collision-free plan for {what}')
            route = self._tcp_path(jt) or [T[:3, 3], np.asarray(goal)]
        if self.check_safety and self.c_safety.service_is_ready():
            r = self._wait_future(self.c_safety.call_async(CheckTrajectorySafety.Request(trajectory=jt)), 30.0,
                                  'trajectory safety check')
            if not r.is_safe:
                raise PhaseFailed('UNSAFE_TRAJECTORY', f'{what}: collision with {r.collision_entity} '
                                                       f'at t={r.time_to_collision:.2f} s')
        self._execute_traj(jt, route, what)

    def _tcp_path(self, jt, max_pts=40):
        """TCP positions along a joint trajectory (forward kinematics) -- the path the monitors must watch."""
        if self.fk is None or not jt.points:
            return None
        idx = [list(jt.joint_names).index(j) for j in ARM_JOINTS]
        step = max(1, len(jt.points) // max_pts)
        pts = [jt.points[k] for k in range(0, len(jt.points), step)] + [jt.points[-1]]
        return [self.fk.fk({j: p.positions[i] for j, i in zip(ARM_JOINTS, idx)})[:3, 3] for p in pts]

    def _interrupted(self):
        if self.interrupt.is_set():
            if self.directives:
                return True
            self.interrupt.clear()        # stale: its directive was already handled
        return False

    def _execute_traj(self, jt, route, what):
        if self._interrupted():
            raise Interrupted()
        self._go(fsm.EXECUTING, what)
        if not self.ac.wait_for_server(timeout_sec=5.0):
            raise PhaseFailed('CONTROLLER', 'trajectory controller not available')
        f = self.ac.send_goal_async(FollowJointTrajectory.Goal(trajectory=jt))
        gh = self._wait_future(f, 10.0, 'send trajectory')
        if not gh.accepted:
            raise PhaseFailed('CONTROLLER', f'trajectory for {what} rejected by the controller')
        self.goal_handle = gh
        start = self.get_clock().now().to_msg()
        active = JointTrajectory(joint_names=list(jt.joint_names), points=jt.points)
        active.header.stamp = start
        self.pub_traj.publish(active)
        if route is not None:
            pa = PoseArray()
            pa.header.frame_id, pa.header.stamp = WORLD_FRAME, start
            for p in route:
                ps = top_down_pose(*p)
                pa.poses.append(ps)
            self.pub_route.publish(pa)
            self.routes.append((what, [np.asarray(p) for p in route]))
            self.path_len += float(sum(np.linalg.norm(np.asarray(b) - np.asarray(a)) for a, b in zip(route, route[1:])))
            self._markers()
        rf = gh.get_result_async()
        while not rf.done():
            if self._interrupted():
                self._cancel_motion()
                raise Interrupted()
            time.sleep(0.02)
        self.goal_handle = None
        self.pub_traj.publish(JointTrajectory())
        self.pub_route.publish(PoseArray())
        code = rf.result().result.error_code
        if self._interrupted():
            raise Interrupted()
        if code != 0:
            raise PhaseFailed('CONTROLLER', f'{what}: controller error {code} {rf.result().result.error_string}')

    def _suction(self, on):
        if not self.c_suction.wait_for_service(timeout_sec=5.0):
            raise PhaseFailed('CONTROLLER', 'gripper service unavailable')
        r = self._wait_future(self.c_suction.call_async(SetBool.Request(data=on)), 10.0, 'suction')
        self._log('suction', on=on, msg=r.message)
        return r.success

    # ================================================================ phases
    def _ph_perceive(self):
        self._go(fsm.PERCEPTION, 'locate target')
        if not self._fresh(2, 15.0):
            raise PhaseFailed('TIMEOUT', 'no perception updates')
        self._acquire_target()

    def _stale_guard(self):
        """Never act on a stale target pose: the target must still be where we planned to grasp it."""
        o = self.obj(self.target)
        if o is None or o.detection_status == PerceptionObject.STATUS_LOST:
            raise PhaseFailed('STALE_TARGET', f'{self.target} not observed any more')
        if o.detection_status == PerceptionObject.STATUS_TRACKED:
            d = float(np.linalg.norm(self.pos(o)[:2] - self.target_pos[:2]))
            if d > 0.015:
                raise PhaseFailed('STALE_TARGET', f'{self.target} is {d * 100:.1f} cm from the planned grasp point')

    def _branch_seed(self, x, y, z_low):
        """Transit configuration above (x, y) from which the straight top-down descent to z_low is PLANNABLE.
        Candidate IK branches are seeded from the home posture (known-good elbow-up branch) and from the current
        joints; each is validated by actually planning the descent (Cartesian, collision-aware) before use."""
        low, high = top_down_pose(x, y, z_low), top_down_pose(x, y, self.TZ + self.transit_h)
        for seed in (list(self.home), self.joints()):
            q_low = self.mc.ik(low, seed, avoid_collisions=False, attempts=2)
            if q_low is None:
                continue
            q_high = self.mc.ik(high, q_low, attempts=2)
            if q_high is None:
                continue
            _, frac = self.mc.cartesian_path(q_high, [low], speed_scale=self.approach_speed)
            if frac >= 0.98:
                return q_high
        return None

    def _grasp_branch_seed(self):
        p = self.target_pos
        top = p[2] + self.target_size[2] / 2
        return self._branch_seed(p[0], p[1], top + 0.002)

    def _ph_pre_grasp(self):
        self._stale_guard()
        p = self.target_pos
        self._move_to(np.array([p[0], p[1], self.TZ + self.transit_h]), f'pre-grasp above {self.target}',
                      seed=self._grasp_branch_seed())

    def _ph_approach(self):
        self._stale_guard()
        self.mc.allow_collision(self.target, CUP_LINKS, True)
        top = self.target_pos[2] + self.target_size[2] / 2
        p = self.target_pos
        goal = [(p[0], p[1], top + 0.002)]
        try:
            self._cartesian(goal, f'approach {self.target}', self.approach_speed * self.speed_factor)
        except PhaseFailed as e:
            if e.kind != 'NO_PLAN':
                raise
            q_pre = self._grasp_branch_seed()            # re-pose onto the grasp IK branch, then descend again
            if q_pre is None:
                raise
            self._log('approach_repose', detail=e.detail)
            self._move_joints(q_pre, 're-pose for approach')
            self._cartesian(goal, f'approach {self.target}', self.approach_speed * self.speed_factor)

    def _ph_grasp(self):
        self._suction(True)
        self.sleep(0.5)

    def _ph_lift(self):
        p = self.tcp()[:3, 3]
        self._cartesian([(p[0], p[1], self.TZ + self.transit_h)], 'lift', self.approach_speed)
        # the object now travels with the cup: attach it in MoveIt so re-plans avoid collisions with it too
        with self.scene_lock:            # no sync tick may re-add the world copy of the object being attached
            self.held = self.target
            self.mc.attach_object(self.target, 'cylinder' if self.objs_cfg[self.target]['shape'] == 'cylinder'
                                  else 'box', self.objs_cfg[self.target]['size'], self.target_size[2] / 2)
            self.sync.forget(self.target)

    def _place_tcp_z(self):
        return self.TZ + 0.004 + self.target_size[2] + 0.004

    def _ph_transport(self):
        x, y = self.place_xy
        self._move_to(np.array([x, y, self.TZ + self.transit_h]), f'transport {self.target}',
                      seed=self._branch_seed(x, y, self._place_tcp_z()))

    def _ph_place(self):
        x, y = self.place_xy
        goal = [(x, y, self._place_tcp_z())]
        try:
            self._cartesian(goal, 'place', self.approach_speed * self.speed_factor)
        except PhaseFailed as e:
            if e.kind != 'NO_PLAN':
                raise
            q_pre = self._branch_seed(x, y, self._place_tcp_z())     # re-pose onto the place IK branch
            if q_pre is None:
                raise
            self._log('place_repose', detail=e.detail)
            self._move_joints(q_pre, 're-pose for place')
            self._cartesian(goal, 'place', self.approach_speed * self.speed_factor)

    def _ph_release(self):
        self._suction(False)
        with self.scene_lock:
            self.mc.detach_object(self.target)
            self.held = ''
            self.sync.forget(self.target)
        self.sleep(0.6)

    def _ph_retreat(self):
        p = self.tcp()[:3, 3]
        self._cartesian([(p[0], p[1], self.TZ + self.transit_h)], 'retreat', self.approach_speed)
        self.mc.allow_collision(self.target, CUP_LINKS, False)

    def _ph_home(self):
        self._go(fsm.PLANNING, 'return home')
        self._move_joints(self.home, 'home')

    # ================================================================ visualisation
    def _markers(self):
        ma = MarkerArray()
        clr = Marker(action=Marker.DELETEALL)
        clr.header.frame_id = WORLD_FRAME
        ma.markers.append(clr)
        n = len(self.routes)
        for i, (what, pts) in enumerate(self.routes[-6:]):
            m = Marker(ns='executed_routes', id=i, type=Marker.LINE_STRIP)
            m.header.frame_id = WORLD_FRAME
            m.pose.orientation.w = 1.0
            last = i == min(n, 6) - 1
            m.scale.x = 0.005 if last else 0.002
            m.color = ColorRGBA(r=0.1, g=0.9, b=0.3, a=0.95) if last else ColorRGBA(r=1.0, g=0.6, b=0.1, a=0.5)
            m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
            ma.markers.append(m)
        if self.routes:
            g = self.routes[-1][1][-1]
            s = Marker(ns='tcp_target', id=0, type=Marker.SPHERE)
            s.header.frame_id = WORLD_FRAME
            s.pose.position = Point(x=float(g[0]), y=float(g[1]), z=float(g[2]))
            s.pose.orientation.w = 1.0
            s.scale.x = s.scale.y = s.scale.z = 0.015
            s.color = ColorRGBA(r=1.0, g=0.1, b=0.6, a=0.9)
            ma.markers.append(s)
        t = Marker(ns='status', id=0, type=Marker.TEXT_VIEW_FACING)
        t.header.frame_id = WORLD_FRAME
        t.pose.position = Point(x=0.0, y=-0.25, z=self.TZ + 0.40)
        t.pose.orientation.w = 1.0
        t.scale.z = 0.02
        t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        t.text = (f'{fsm.NAMES[self.sm.state]} / {self.phase}\nfailures {self.failures}  recoveries {self.recoveries}'
                  + (f'\nactive: {FAILURE_NAMES.get(self.active_failure)}' if self.active_failure else ''))
        ma.markers.append(t)
        self.pub_mk.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    n = Supervisor()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(n)
    n.create_timer(1.0, n._markers)
    try:
        while rclpy.ok():
            try:
                ex.spin()
            except KeyboardInterrupt:
                raise
            except Exception as e:  # noqa: BLE001  -- keep serving; never destroy the node under a running task
                import traceback
                n.get_logger().error(f'executor callback exception (continuing): {e!r}\n{traceback.format_exc()}')
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
