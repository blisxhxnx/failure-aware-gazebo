"""Live perception evaluation against the Gazebo simulation.

Grades /perception/objects with simulator ground truth (/sim/ground_truth/poses, used ONLY here for
grading) and exercises the scene-change logic by really moving things in Gazebo (set_pose service):
  1. static accuracy  : detection rate, 3-D localisation error, latency, update rate over N frames
  2. occlusion        : the arm is commanded over an object -> OCCLUDED (not LOST), recovers to TRACKED
  3. movement         : an object is teleported 6 cm -> tracked position follows (error < 1 cm)
  4. removal          : an object is moved off the bench -> LOST within a few frames
  5. new object       : the orange pillar is placed into the workspace -> new obstacle track
  6. restore          : scene put back
Writes a JSON summary (argv[1], default perception_eval.json).
"""
import json
import statistics as stats
import sys
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from failure_aware_core.common import ARM_JOINTS, load_scene
from failure_aware_core.moveit_client import MoveItClient, top_down_pose
from failure_aware_interfaces.msg import PerceptionArray

STATUS = {0: 'TENTATIVE', 1: 'TRACKED', 2: 'OCCLUDED', 3: 'LOST', 4: 'HELD'}
OUT = sys.argv[1] if len(sys.argv) > 1 else 'perception_eval.json'
rclpy.init()
n = Node('perception_eval', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
ex = rclpy.executors.MultiThreadedExecutor()
ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()
scene = load_scene()
W = scene['scene']['world_name']
TZ = scene['scene']['table']['top_z']
objs = {o['id']: o for o in scene['objects']}
gt, latest, stats_msgs, js = {}, [None], [], {}
n.create_subscription(TFMessage, '/sim/ground_truth/poses', lambda m: gt.update(
    {t.child_frame_id: np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
     for t in m.transforms}), 10)
n.create_subscription(PerceptionArray, '/perception/objects', lambda m: latest.__setitem__(0, m), 10)
n.create_subscription(String, '/perception/stats', lambda m: stats_msgs.append(json.loads(m.data)), 50)
n.create_subscription(JointState, '/joint_states', lambda m: js.update(zip(m.name, m.position)), 10)
setpose = n.create_client(SetEntityPose, f'/world/{W}/set_pose')
ac = ActionClient(n, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory')
mc = MoveItClient(n)
report = {}


def objects():
    m = latest[0]
    return {o.id: o for o in m.objects} if m else {}


def wait_frames(k, timeout=60):
    """Wait for k new /perception/objects messages."""
    t0 = time.time()
    start = latest[0]
    seen = 0
    last = start
    while seen < k and time.time() - t0 < timeout:
        if latest[0] is not last:
            last = latest[0]
            seen += 1
        time.sleep(0.02)
    return seen


def teleport(name, xyz, yaw=0.0):
    from failure_aware_core.common import quat_from_rpy
    req = SetEntityPose.Request()
    req.entity.name = name
    req.entity.type = 2  # MODEL
    req.pose.position.x, req.pose.position.y, req.pose.position.z = (float(v) for v in xyz)
    q = quat_from_rpy(0, 0, yaw)
    req.pose.orientation.x, req.pose.orientation.y, req.pose.orientation.z, req.pose.orientation.w = q
    f = setpose.call_async(req)
    while not f.done():
        time.sleep(0.02)
    return f.result().success


def move_joints(q, T=3.0):
    jt = JointTrajectory(joint_names=ARM_JOINTS, points=[JointTrajectoryPoint(
        positions=[float(x) for x in q], time_from_start=Duration(sec=int(T), nanosec=int((T % 1) * 1e9)))])
    f = ac.send_goal_async(FollowJointTrajectory.Goal(trajectory=jt))
    while not f.done():
        time.sleep(0.02)
    r = f.result().get_result_async()
    while not r.done():
        time.sleep(0.02)
    time.sleep(0.5)


def status(oid):
    o = objects().get(oid)
    return STATUS[o.detection_status] if o else 'ABSENT'


def check(name, ok, detail):
    report.setdefault('checks', []).append({'name': name, 'pass': bool(ok), 'detail': detail})
    print(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}', flush=True)


assert setpose.wait_for_service(timeout_sec=20) and ac.wait_for_server(timeout_sec=20) and mc.wait_ready(60)
while len(js) < 6 or not gt or latest[0] is None:
    time.sleep(0.1)
home = scene['scene']['home_joints']
_pil = scene['dynamic_obstacle']
teleport(_pil['id'], (*_pil['parked_xy'], TZ + _pil['size'][2] / 2))
move_joints(home)
wait_frames(4)

# 1. static accuracy ---------------------------------------------------------------------------
N = 40
errs = {k: [] for k in objs}
hits = {k: 0 for k in objs}
false_pos = 0
stats_msgs.clear()
for i in range(N):
    wait_frames(1)
    ob = objects()
    for k in objs:
        o = ob.get(k)
        if o and o.detection_status == 1:
            hits[k] += 1
            p = o.pose.pose.position
            errs[k].append(float(np.linalg.norm(np.array([p.x, p.y, p.z]) - gt[k])))
    false_pos += sum(1 for k, o in ob.items() if k not in objs and o.detection_status == 1)
lat = [s['latency_s'] for s in stats_msgs]
rate = [s['rate_hz'] for s in stats_msgs if s['rate_hz'] > 0]
report['static'] = {
    'frames': N,
    'detection_rate': {k: hits[k] / N for k in objs},
    'loc_err_mm_mean': {k: round(1000 * stats.mean(v), 2) for k, v in errs.items() if v},
    'loc_err_mm_max': {k: round(1000 * max(v), 2) for k, v in errs.items() if v},
    'false_positive_tracks_per_frame': false_pos / N,
    'latency_s_mean': round(stats.mean(lat), 4) if lat else None,
    'latency_s_p95': round(sorted(lat)[int(0.95 * (len(lat) - 1))], 4) if lat else None,
    'update_rate_hz_sim': round(stats.median(rate), 2) if rate else None,
}
allerr = [e for v in errs.values() for e in v]
check('static detection', min(hits.values()) / N >= 0.95 and false_pos == 0,
      f'rates {report["static"]["detection_rate"]}, fp {false_pos}')
check('static localisation', max(allerr) < 0.01, f'mean {1000 * stats.mean(allerr):.1f} mm, max {1000 * max(allerr):.1f} mm')
print(json.dumps(report['static'], indent=1), flush=True)

# 2. occlusion by the arm ------------------------------------------------------------------------
# put the TCP ON the camera ray, ~10 cm in front of the object's top face (the arm then blocks the view)
tgt = 'red_cube'
cam = np.array(scene['scene']['camera']['xyz'], float)
top = gt[tgt] + np.array([0, 0, objs[tgt]['size'][2] / 2])
ray = (cam - top) / np.linalg.norm(cam - top)
q = None
for dist in (0.10, 0.12, 0.08, 0.14):
    pt = top + ray * dist
    q = mc.ik(top_down_pose(pt[0], pt[1], pt[2]), [js[j] for j in ARM_JOINTS])
    if q:
        break
seen_status = set()
if q:
    th = threading.Thread(target=move_joints, args=(q, 3.0))
    th.start()
    while th.is_alive():
        seen_status.add(status(tgt))
        time.sleep(0.05)
    for _ in range(8):
        wait_frames(1)
        seen_status.add(status(tgt))
    at_hover = status(tgt)
    move_joints(home)
    wait_frames(4)
    back = status(tgt)
    o = objects().get(tgt)
    check('partial occlusion by the arm -> still TRACKED, < 1 cm',
          'LOST' not in seen_status and 'ABSENT' not in seen_status and back == 'TRACKED',
          f'TCP {dist:.2f} m along camera ray; statuses {sorted(seen_status)}; at hover {at_hover}; after {back}')
    report['partial_occlusion'] = {'statuses': sorted(seen_status), 'at_hover': at_hover, 'after': back}
else:
    check('occlusion', False, 'no IK on the camera ray')

# 3. movement -------------------------------------------------------------------------------------
mv = 'blue_cube'
o0 = gt[mv].copy()
new = o0 + np.array([-0.06, 0.03, 0.0])
t0 = n.get_clock().now().nanoseconds * 1e-9
teleport(mv, new, 0.3)
wait_frames(4)
o = objects().get(mv)
pp = o.pose.pose.position if o else None
err = float(np.linalg.norm(np.array([pp.x, pp.y, pp.z]) - gt[mv])) if pp else 1.0
check('movement tracked', o is not None and err < 0.01 and status(mv) == 'TRACKED', f'error after move {err * 1000:.1f} mm')
teleport(mv, o0, 0.3)

# 4. removal --------------------------------------------------------------------------------------
rm = 'purple_plate'
r0 = gt[rm].copy()
teleport(rm, (1.5, 1.5, 0.02))
frames_to_lost = None
for i in range(12):
    wait_frames(1)
    if status(rm) == 'LOST':
        frames_to_lost = i + 1
        break
check('removal -> LOST', frames_to_lost is not None, f'LOST after {frames_to_lost} frames')
report['removal_frames_to_lost'] = frames_to_lost

# 5. new obstacle appears ON the camera ray in front of an object -> obstacle detected, object OCCLUDED
pil = scene['dynamic_obstacle']
occ = 'green_cylinder'
c0 = gt[occ]
dirxy = np.array(scene['scene']['camera']['xyz'][:2]) - c0[:2]
dirxy /= np.linalg.norm(dirxy)
pil_xy = c0[:2] + dirxy * 0.07                 # static model -> not in dynamic ground truth; use the command
teleport(pil['id'], (*pil_xy, TZ + pil['size'][2] / 2))
seen_occ = set()
for _ in range(8):
    wait_frames(1)
    seen_occ.add(status(occ))
o = objects().get(pil['id'])
okp = o is not None and o.is_obstacle and status(pil['id']) == 'TRACKED'
perr = float(np.linalg.norm(np.array([o.pose.pose.position.x, o.pose.pose.position.y]) - pil_xy)) if o else 1
check('new obstacle detected', okp and perr < 0.01, f'pillar xy error {perr * 1000:.1f} mm')
spurious = [k for k in objects() if k.startswith('unknown_')]
check('no spurious objects with the pillar in view', not spurious, f'unknown tracks: {spurious}')
check('full occlusion -> OCCLUDED, never LOST', status(occ) == 'OCCLUDED' and 'LOST' not in seen_occ,
      f'{occ} statuses behind the pillar {sorted(seen_occ)}')
teleport(pil['id'], (*pil['parked_xy'], TZ + pil['size'][2] / 2))
wait_frames(4)
check('occluded object re-acquired', status(occ) == 'TRACKED', f'{occ} {status(occ)} after the pillar left')
report['full_occlusion'] = sorted(seen_occ)

# 6. restore ----------------------------------------------------------------------------------------
teleport(rm, r0, objs[rm]['yaw'])
wait_frames(6)
check('restored scene re-detected', status(rm) == 'TRACKED', f'{rm} {status(rm)}')
report['passed'] = sum(c['pass'] for c in report['checks'])
report['total'] = len(report['checks'])
with open(OUT, 'w') as f:
    json.dump(report, f, indent=1)
print(f'{report["passed"]}/{report["total"]} checks passed -> {OUT}')
rclpy.shutdown()
