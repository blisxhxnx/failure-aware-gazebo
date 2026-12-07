"""Software-level validation of the HARDWARE configuration without a robot (acceptance test I).

Run against:  ros2 launch failure_aware_bringup hardware.launch.py backend:=mock perception:=false \
                  planning:=false monitors:=false recovery:=false supervisor:=false
Checks the real hardware_adapter_node (mock backend) through the same interfaces MoveIt/supervisor use.
"""
import json
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from failure_aware_core.common import ARM_JOINTS
from failure_aware_core.moveit_client import MoveItClient

rclpy.init()
n = Node('hardware_mock_test')
ex = rclpy.executors.MultiThreadedExecutor()
ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()
js, status = {}, {}
n.create_subscription(JointState, '/joint_states', lambda m: js.update(zip(m.name, m.position)), 10)
n.create_subscription(String, '/hardware/status', lambda m: status.update(json.loads(m.data)),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
ac = ActionClient(n, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory')
c_en = n.create_client(SetBool, '/hardware/enable')
c_pump = n.create_client(SetBool, '/gripper/suction')
estop = n.create_publisher(Bool, '/emergency_stop', 10)
mc = MoveItClient(n)
res = []


def check(name, ok, detail=''):
    res.append((name, bool(ok)))
    print(f'[{"PASS" if ok else "FAIL"}] {name} {detail}', flush=True)


def wait(f, t=30):
    t0 = time.time()
    while not f.done() and time.time() - t0 < t:
        time.sleep(0.02)
    return f.result() if f.done() else None


def send(jt, wait_result=True):
    gh = wait(ac.send_goal_async(FollowJointTrajectory.Goal(trajectory=jt)))
    if gh is None or not gh.accepted:
        return 'rejected', None
    if not wait_result:
        return 'accepted', gh
    r = wait(gh.get_result_async(), 60)
    return ('ok' if r and r.result.error_code == 0 else f'error {r.result.error_code if r else "timeout"}'), gh


assert ac.wait_for_server(timeout_sec=30) and c_en.wait_for_service(timeout_sec=30)
while len(js) < 6:
    time.sleep(0.1)
q0 = [js[j] for j in ARM_JOINTS]
check('joint_states published by the adapter', len(js) >= 6, str([round(v, 3) for v in q0]))
check('adapter starts with motors DISABLED', status.get('enabled') is False, str(status))
goal = list(q0)
goal[0] += 0.4
goal[1] -= 0.2
mc.wait_ready(60)
jt = mc.plan_to_joints(q0, goal, speed_scale=0.3)
check('MoveIt plans in the hardware configuration', jt is not None, f'{len(jt.points) if jt else 0} points')
r, _ = send(jt)
check('trajectory rejected while disabled', r == 'rejected', r)
e = wait(c_en.call_async(SetBool.Request(data=True)))
check('explicit arming (/hardware/enable true)', e and e.success, e.message if e else '')
r, _ = send(jt)
time.sleep(0.5)
err = max(abs(js[j] - g) for j, g in zip(ARM_JOINTS, goal))
check('MoveIt trajectory executed by the adapter', r == 'ok' and err < 0.05, f'{r}, final error {err:.4f} rad')
bad = JointTrajectory(joint_names=list(ARM_JOINTS), points=[JointTrajectoryPoint(
    positions=[3.5] + goal[1:], time_from_start=Duration(sec=3))])
r, _ = send(bad)
check('out-of-limit trajectory refused', r != 'ok', r)
p = wait(c_pump.call_async(SetBool.Request(data=True)))
p2 = wait(c_pump.call_async(SetBool.Request(data=False)))
check('suction service (vendor pump pins)', p and p.success and p2 and p2.success)
q1 = [js[j] for j in ARM_JOINTS]
far = list(q1)
far[0] -= 1.0
slow = JointTrajectory(joint_names=list(ARM_JOINTS), points=[JointTrajectoryPoint(positions=far, time_from_start=Duration(sec=6))])
r, gh = send(slow, wait_result=False)
time.sleep(1.5)
estop.publish(Bool(data=True))
rr = wait(gh.get_result_async(), 20) if gh else None
time.sleep(0.5)
moved = abs(js[ARM_JOINTS[0]] - q1[0])
check('e-stop aborts running motion', rr is not None and rr.result.error_code != 0 and moved < 0.9,
      f'error_code {rr.result.error_code if rr else None}, joint1 moved {moved:.2f} of 1.0 rad')
r, _ = send(jt)
check('goals rejected while e-stop latched', r == 'rejected', r)
e = wait(c_en.call_async(SetBool.Request(data=True)))
check('re-enable refused while e-stop latched', e is not None and not e.success, e.message if e else '')
estop.publish(Bool(data=False))
time.sleep(0.5)
e = wait(c_en.call_async(SetBool.Request(data=True)))
check('e-stop cleared + re-armed', e and e.success)
wait(c_en.call_async(SetBool.Request(data=False)))
print(f'{sum(ok for _, ok in res)}/{len(res)} checks passed')
rclpy.shutdown()
