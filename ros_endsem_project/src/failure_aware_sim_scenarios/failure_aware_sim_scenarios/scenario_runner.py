#!/usr/bin/env python3
"""Repeatable demonstration scenarios in the Gazebo simulation.

    ros2 run failure_aware_sim_scenarios scenario_runner --scenario normal|trajectory_deviation|dynamic_obstacle|all
        [--repeat N] [--out DIR]

Per run: reset the world (/sim/reset_scene) and the arm (home), wait until perception tracks every object,
send ONE ExecuteManipulation task to the supervisor, inject the scenario's failure at a defined point of the
OBSERVED execution (phase + sim-time delay), wait for the result, then GRADE it with simulator ground truth
(used only here, never by the system under test): success only if the target physically rests inside the
tray, the expected failure was detected and the expected recovery directive was issued.
Outputs: <out>/scenarios.csv (one row per run) and <out>/<scenario>_<run>.json (events, directives, reports,
supervisor event log, timings).
"""
import argparse
import csv
import json
import os
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseArray
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from failure_aware_core.common import ARM_JOINTS, FAILURE_NAMES, STATE_NAMES, load_scene, stamp_to_sec
from failure_aware_core.events import EVENT_QOS, STATE_QOS
from failure_aware_core.moveit_client import MoveItClient
from failure_aware_interfaces.action import ExecuteManipulation
from failure_aware_interfaces.msg import FailureEvent, PerceptionArray, RecoveryDirective, SystemState
from failure_aware_interfaces.srv import TriggerFailure

TF = TriggerFailure.Request
ACT = {0: 'NONE', 1: 'REPLAN_FROM_CURRENT', 4: 'SAFE_ABORT', 5: 'WAIT_AND_RETRY'}

# scenario numbers 2 and 3 match FailureEvent.failure_type (2 = TRAJECTORY_DEVIATION, 3 = DYNAMIC_OBSTACLE)
SCENARIOS = {
    'normal': dict(n=1, target='red_cube', expect_types=[],
                   desc='detect, grasp and place the red cube with no injected failure'),
    'trajectory_deviation': dict(n=2, target='red_cube', trigger=('transport', 1.0, TF.TYPE_TRAJECTORY_DEVIATION),
                                 expect_types=[2], expect_actions=['REPLAN_FROM_CURRENT'],
                                 desc='forearm pushed during transport -> deviation -> stop, replan from current'),
    'dynamic_obstacle': dict(n=3, target='red_cube', trigger=('transport', 0.6, TF.TYPE_DYNAMIC_OBSTACLE),
                             expect_types=[3], expect_actions=['REPLAN_FROM_CURRENT'],
                             desc='pillar placed on the active transport route -> stop, LPA* replan around it'),
}


class Runner(Node):
    def __init__(self):
        super().__init__('scenario_runner', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.scene = load_scene()
        self.TZ = self.scene['scene']['table']['top_z']
        self.tray = self.scene['scene']['place_tray']
        self.js = {}
        self.state = SystemState()
        self.objs = {}
        self.route = None
        self.events, self.directives, self.reports, self.sup_events = [], [], [], []
        self.lock = threading.Lock()
        self.create_subscription(JointState, '/joint_states', lambda m: self.js.update(zip(m.name, m.position)), 10)
        self.create_subscription(SystemState, '/system_state', lambda m: setattr(self, 'state', m), STATE_QOS)
        self.create_subscription(PerceptionArray, '/perception/objects',
                                 lambda m: setattr(self, 'objs', {o.id: o for o in m.objects}), 5)
        self.create_subscription(PoseArray, '/supervisor/active_route', self._on_route, 5)
        self.create_subscription(FailureEvent, '/failure_event', lambda m: self._rec(self.events, m), EVENT_QOS)
        self.create_subscription(RecoveryDirective, '/recovery/directive', lambda m: self._rec(self.directives, m), EVENT_QOS)
        self.create_subscription(FailureEvent, '/recovery/report', lambda m: self._rec(self.reports, m), EVENT_QOS)
        self.create_subscription(String, '/supervisor/events', lambda m: self._rec(self.sup_events, json.loads(m.data)), 50)
        # scenario-name banner, shown in the Gazebo GUI (ImageDisplay "Scenario", bridged ROS -> GZ)
        self.pub_banner = self.create_publisher(Image, '/sim/scenario_banner', 1)
        self.banner = banner_image('')
        self.create_timer(1.0, lambda: self.pub_banner.publish(self.banner))
        self.c_trig = self.create_client(TriggerFailure, '/trigger_failure')
        self.c_reset = self.create_client(Trigger, '/sim/reset_scene')
        self.ac_task = ActionClient(self, ExecuteManipulation, '/execute_manipulation')
        self.ac_jtc = ActionClient(self, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory')
        self.mc = MoveItClient(self)
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        # ground truth for GRADING ONLY: private node spun on demand (lazy bridge, no 500 Hz stream)
        self.gt_node = rclpy.create_node('scenario_runner_gt')
        self.gt_exec = SingleThreadedExecutor()
        self.gt_exec.add_node(self.gt_node)

    def set_banner(self, text):
        self.banner = banner_image(text)
        self.pub_banner.publish(self.banner)

    def _rec(self, lst, m):
        with self.lock:
            lst.append(m)

    def _on_route(self, m):
        self.route = np.array([[p.position.x, p.position.y, p.position.z] for p in m.poses]) if m.poses else None

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, f, t=60.0):
        t0 = time.time()
        while not f.done():
            if time.time() - t0 > t:
                return None
            time.sleep(0.02)
        return f.result()

    def ground_truth(self, timeout=3.0):
        got = {}
        sub = self.gt_node.create_subscription(TFMessage, '/sim/ground_truth/poses', lambda m: got.update(
            {t.child_frame_id: np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
             for t in m.transforms}), 1)
        t_end = time.time() + timeout
        while not got and time.time() < t_end:
            self.gt_exec.spin_once(timeout_sec=0.05)
        self.gt_node.destroy_subscription(sub)
        return got

    # ------------------------------------------------------------ setup
    def reset(self):
        r = self.wait(self.c_reset.call_async(Trigger.Request()), 30)
        if not (r and r.success):
            raise RuntimeError(f'scene reset failed: {r.message if r else "timeout"}')
        q = [self.js[j] for j in ARM_JOINTS]
        home = self.scene['scene']['home_joints']
        if max(abs(a - b) for a, b in zip(q, home)) > 0.02:
            jt = self.mc.plan_to_joints(q, home, speed_scale=0.5)
            if jt is None:
                # test-harness fallback (never used by the system under test): slow direct joint move home
                from builtin_interfaces.msg import Duration
                from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
                self.get_logger().warn('reset: MoveIt could not plan home -> slow direct joint move')
                jt = JointTrajectory(joint_names=list(ARM_JOINTS), points=[JointTrajectoryPoint(
                    positions=[float(v) for v in home], time_from_start=Duration(sec=8))])
            gh = self.wait(self.ac_jtc.send_goal_async(FollowJointTrajectory.Goal(trajectory=jt)), 10)
            self.wait(gh.get_result_async(), 120)
        # perception must have re-acquired every object at its reset pose
        want = {o['id'] for o in self.scene['objects']}
        t_end = time.time() + 60
        while time.time() < t_end:
            tracked = {k for k, o in self.objs.items() if o.detection_status == 1}
            if want <= tracked and self.state.current_state in (SystemState.STATE_IDLE, SystemState.STATE_COMPLETED,
                                                                 SystemState.STATE_ABORTED):
                break
            time.sleep(0.2)
        time.sleep(2.0)

    def inject(self, ftype, scn, magnitude=0.0):
        req = TriggerFailure.Request(failure_type=ftype, magnitude=float(magnitude), target_object_id=scn['target'])
        if ftype == TF.TYPE_DYNAMIC_OBSTACLE:
            req.target_object_id = self.scene['dynamic_obstacle']['id']
            p = self._route_point_ahead()
            if p is not None:
                req.target_new_pose.position.x, req.target_new_pose.position.y = float(p[0]), float(p[1])
        if ftype == TF.TYPE_TRAJECTORY_DEVIATION:
            req.magnitude = float(magnitude or scn.get('force', 50.0))   # > joint effort limits (2-5 Nm) at ~0.15 m lever
            req.obstacle_dimensions.x = float(scn.get('push_s', 1.0))   # measured during motion: 50 N x 0.6 s -> 0.27 rad, x 1.2 s -> 0.69 rad
        r = self.wait(self.c_trig.call_async(req), 30)
        return (r.success, r.message) if r else (False, 'trigger timeout')

    def _route_point_ahead(self, ahead=0.13):
        """A point on the ACTIVE route ahead of the TCP for the obstacle to land on -- but clear of the robot
        itself: > 8 cm from the TCP and > 7 cm from the arm's top-down footprint (base -> TCP segment), so the
        teleported pillar is an obstacle in the way, never an object dropped onto the arm."""
        r = self.route
        if r is None or len(r) < 2:
            return None
        from failure_aware_monitors.geometry import remaining_route
        tcp = self.mc_tcp()
        rem = remaining_route(r, tcp) if tcp is not None else r
        base = np.array(self.scene['scene']['robot_mount']['xyz'][:2], float)

        def clear_of_robot(p):
            if tcp is None:
                return True
            t2 = np.asarray(tcp[:2], float)
            seg = t2 - base
            u = min(max(float((p[:2] - base) @ seg) / max(float(seg @ seg), 1e-9), 0.0), 1.0)
            d_arm = float(np.linalg.norm(p[:2] - (base + u * seg)))
            return float(np.linalg.norm(p[:2] - t2)) > 0.08 and d_arm > 0.07

        cum = [0.0]
        for a_, b_ in zip(rem, rem[1:]):
            cum.append(cum[-1] + float(np.linalg.norm(b_[:2] - a_[:2])))
        for want in (ahead, ahead + 0.03, ahead - 0.03, ahead + 0.06, ahead - 0.05):
            for k in range(1, len(rem)):
                if cum[k] >= want:
                    f = (want - cum[k - 1]) / max(cum[k] - cum[k - 1], 1e-9)
                    p = rem[k - 1] + (rem[k] - rem[k - 1]) * f
                    if clear_of_robot(p):
                        return p
                    break
        return None

    def mc_tcp(self):
        try:
            from failure_aware_core.common import transform_to_matrix
            t = self.tf.lookup_transform('world', 'suction_tcp', rclpy.time.Time())
            return transform_to_matrix(t.transform)[:3, 3]
        except Exception:  # noqa: BLE001
            return None

    # ------------------------------------------------------------ one run
    def run(self, name, k, out_dir):
        scn = SCENARIOS[name]
        self.get_logger().info(f'===== scenario {scn["n"]} {name} run {k}: {scn["desc"]}')
        self.set_banner(name.replace('_', ' ').upper())
        self.reset()
        with self.lock:
            self.events.clear(), self.directives.clear(), self.reports.clear(), self.sup_events.clear()
        gt0 = self.ground_truth()
        rec = {'scenario': name, 'n': scn['n'], 'run': k, 'description': scn['desc'], 'inject': None}
        t_start = self.now()
        g = ExecuteManipulation.Goal(target_id=scn['target'], retry_allowed=True, planner_algorithm='lpastar')
        gh = self.wait(self.ac_task.send_goal_async(g), 30)
        if gh is None or not gh.accepted:
            raise RuntimeError('task goal rejected')
        rf = gh.get_result_async()
        t_inject, phase_t0 = None, None
        trig = scn.get('trigger')
        while not rf.done():
            st = self.state
            if trig and t_inject is None:
                ph, delay, ftype = trig
                if st.phase == ph and st.current_state == SystemState.STATE_EXECUTING:
                    phase_t0 = phase_t0 or self.now()
                    if self.now() - phase_t0 >= delay:
                        ok, msg = self.inject(ftype, scn, scn.get('magnitude', 0.0))
                        t_inject = self.now()
                        rec['inject'] = msg
                        self.get_logger().warn(f'injected at t={t_inject - t_start:.2f} s: {msg}')
                else:
                    phase_t0 = None if st.phase != ph else phase_t0
            if self.now() - t_start > 1500:
                gh.cancel_goal_async()
                break
            time.sleep(0.05)
        res = self.wait(rf, 120)
        t_end = self.now()
        time.sleep(1.5)
        gt1 = self.ground_truth()
        r = res.result if res else None
        rec.update(self._grade(scn, r, gt0, gt1, t_start, t_inject, t_end))
        with open(os.path.join(out_dir, f'{name}_{k}.json'), 'w') as f:
            json.dump({**rec, 'failure_events': [self._ev(e) for e in self.events],
                       'directives': [{'event': d.event_id, 'action': ACT[d.action], 'attempt': d.attempt,
                                       'reason': d.reason, 't': stamp_to_sec(d.stamp)} for d in self.directives],
                       'reports': [{'event': x.event_id, 'status': x.recovery_status, 't': stamp_to_sec(x.stamp)}
                                   for x in self.reports],
                       'supervisor_log': self.sup_events}, f, indent=1, default=float)
        self.get_logger().info(f'===== {name} run {k}: {"PASS" if rec["pass"] else "FAIL"} -- {rec["verdict"]}')
        return rec

    @staticmethod
    def _ev(e):
        return {'id': e.event_id, 'type': FAILURE_NAMES.get(e.failure_type), 'source': e.source, 'severity': e.severity,
                'entity': e.affected_entity_id, 'description': e.description, 't': stamp_to_sec(e.stamp),
                't_condition': stamp_to_sec(e.condition_stamp)}

    def _grade(self, scn, r, gt0, gt1, t_start, t_inject, t_end):
        tgt = scn['target']
        types = [e.failure_type for e in self.events]
        actions = [ACT[d.action] for d in self.directives]
        p = gt1.get(tgt)
        tray_c = np.array(self.tray['center'])
        in_tray = bool(p is not None and np.all(np.abs(p[:2] - tray_c) < self.tray['size'][0] / 2 - 0.005)
                       and abs(p[2] - (self.TZ + 0.004 + [o for o in self.scene['objects'] if o['id'] == tgt][0]['size'][2] / 2)) < 0.012)
        first = None
        for e in self.events:
            if e.failure_type in scn['expect_types'] and (t_inject is None or stamp_to_sec(e.stamp) >= t_inject - 0.5):
                first = e
                break
        det_latency = (stamp_to_sec(first.stamp) - t_inject) if (first is not None and t_inject) else None
        rec_times = []
        for x in self.sup_events:
            if x.get('log') == 'recovered':
                ev = next((e for e in self.events if e.event_id == x['event']), None)
                if ev is not None:
                    rec_times.append(x['t'] - stamp_to_sec(ev.stamp))
        detected = all(t in types for t in scn['expect_types'])
        acted = all(a in actions for a in scn.get('expect_actions', []))
        msg = r.message if r else 'no result'
        ok = bool(r and r.success and in_tray and detected and acted and (scn['expect_types'] or not types))
        verdict = (f'success={bool(r and r.success)} in_tray={in_tray} detected={detected} recovered={acted}'
                   + ('' if scn['expect_types'] else f' unexpected_events={[FAILURE_NAMES[t] for t in types]}'))
        return {'pass': ok, 'verdict': verdict, 'task_success': bool(r and r.success), 'message': msg,
                'final_state': STATE_NAMES.get(r.final_state) if r else None,
                'exec_time_s': round(t_end - t_start, 2), 'task_time_s': round(r.total_time_s, 2) if r else None,
                'inject_at_s': round(t_inject - t_start, 2) if t_inject else None,
                'detection_latency_s': round(det_latency, 3) if det_latency is not None else None,
                'recovery_time_s': round(max(rec_times), 2) if rec_times else None,
                'failures': r.failures_detected if r else None, 'recoveries': r.recoveries_succeeded if r else None,
                'replans': r.total_replans if r else None, 'path_length_m': round(r.path_length_m, 3) if r else None,
                'event_types': '|'.join(FAILURE_NAMES[t] for t in types), 'actions': '|'.join(actions),
                'target_final_xyz': [round(float(v), 3) for v in p] if p is not None else None, 'in_tray': in_tray}


def banner_image(text, w=520, h=84):
    """rgb8 sensor_msgs/Image with `text` centred in large white letters on a dark band."""
    import cv2
    img = np.full((h, w, 3), (32, 36, 44), np.uint8)
    if text:
        font, th = cv2.FONT_HERSHEY_DUPLEX, 2
        scale = 1.5
        while scale > 0.5 and cv2.getTextSize(text, font, scale, th)[0][0] > w - 30:
            scale -= 0.1
        (tw, tht), _ = cv2.getTextSize(text, font, scale, th)
        cv2.putText(img, text, ((w - tw) // 2, (h + tht) // 2), font, scale, (255, 255, 255), th, cv2.LINE_AA)
    msg = Image(height=h, width=w, encoding='rgb8', is_bigendian=0, step=w * 3, data=img.tobytes())
    msg.header.frame_id = 'scenario_banner'
    return msg


def main(argv=None):
    import sys
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', default='normal', choices=list(SCENARIOS) + ['all'])
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--out', default=os.path.expanduser('~/ros_endsem_project/results/scenarios'))
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    n = Runner()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    for c in (n.c_trig, n.c_reset):
        if not c.wait_for_service(timeout_sec=60):
            print(f'{c.srv_name} not available (is the simulation running?)')
            return 2
    n.ac_task.wait_for_server(timeout_sec=60)
    n.ac_jtc.wait_for_server(timeout_sec=60)
    n.mc.wait_ready(60)
    while len(n.js) < 6:
        time.sleep(0.1)
    names = list(SCENARIOS) if a.scenario == 'all' else [a.scenario]
    csv_path = os.path.join(a.out, 'scenarios.csv')
    new = not os.path.exists(csv_path)
    rows = []
    for name in names:
        for k in range(a.repeat):
            try:
                rec = n.run(name, k, a.out)
            except Exception as e:  # noqa: BLE001
                rec = {'scenario': name, 'n': SCENARIOS[name]['n'], 'run': k, 'pass': False, 'verdict': f'runner error {e!r}'}
                n.get_logger().error(rec['verdict'])
            rows.append(rec)
            keys = ['scenario', 'n', 'run', 'pass', 'verdict', 'task_success', 'final_state', 'message', 'exec_time_s',
                    'task_time_s', 'inject_at_s', 'detection_latency_s', 'recovery_time_s', 'failures', 'recoveries',
                    'replans', 'path_length_m', 'event_types', 'actions', 'in_tray', 'target_final_xyz', 'inject']
            with open(csv_path, 'a', newline='') as f:
                w = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
                if new:
                    w.writeheader()
                    new = False
                w.writerow({k2: rec.get(k2) for k2 in keys})
    n.set_banner('')                     # clear the Gazebo banner when the runner finishes
    time.sleep(1.5)
    print('\n=== scenario summary ===')
    for r in rows:
        print(f'{r["n"]} {r["scenario"]:22s} run {r["run"]}: {"PASS" if r["pass"] else "FAIL"}  {r.get("verdict")}  '
              f'time {r.get("exec_time_s")} s  detect {r.get("detection_latency_s")} s  recovery {r.get("recovery_time_s")} s')
    rclpy.shutdown()
    return 0 if all(r['pass'] for r in rows) else 1


if __name__ == '__main__':
    import sys
    sys.exit(main())
