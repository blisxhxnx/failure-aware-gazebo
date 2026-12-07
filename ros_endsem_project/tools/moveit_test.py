import rclpy, threading, time, math, sys
import numpy as np
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from failure_aware_core.moveit_client import MoveItClient, top_down_pose
from failure_aware_core.common import ARM_JOINTS
rclpy.init(); n=Node('mtest', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
ex=rclpy.executors.MultiThreadedExecutor(); ex.add_node(n); threading.Thread(target=ex.spin,daemon=True).start()
js={}
n.create_subscription(JointState,'/joint_states',lambda m: js.update(zip(m.name,m.position)),10)
mc=MoveItClient(n); print('ready',mc.wait_ready(90))
while len(js)<6: time.sleep(0.1)
cur=[js[j] for j in ARM_JOINTS]
TZ=0.75
# reachability of top-down poses at grasp height (tcp at cube top 0.03) and transit height (0.10)
for h in (0.031, 0.10):
  row=[]
  for x in (0.08,0.12,0.16,0.20,0.24,0.27):
    for y in (-0.2,-0.1,0.0,0.1,0.2):
      yaw=0.0
      q=mc.ik(top_down_pose(x,y,TZ+h,yaw),cur,attempts=4)
      row.append(f'{x:.2f},{y:+.1f}:{"Y" if q else "."}')
  print('h=',h,' '.join(row))
q=mc.ik(top_down_pose(0.17,-0.10,TZ+0.10),cur)
print('ik',q)
jt=mc.plan_to_joints(cur,q)
print('ompl points',len(jt.points) if jt else None)
ac=ActionClient(n,FollowJointTrajectory,'/arm_group_controller/follow_joint_trajectory'); ac.wait_for_server()
g=FollowJointTrajectory.Goal(trajectory=jt); f=ac.send_goal_async(g)
while not f.done(): time.sleep(0.05)
if not f.result().accepted: print('GOAL REJECTED by controller'); rclpy.shutdown(); sys.exit(1)
ts=[p.time_from_start.sec+p.time_from_start.nanosec*1e-9 for p in jt.points]; print('traj duration s',round(ts[-1],2))
r=f.result().get_result_async()
while not r.done(): time.sleep(0.05)
time.sleep(1.0)
print('exec result',r.result().result.error_code,'final err',np.round(np.array([js[j] for j in ARM_JOINTS])-np.array(q),4))
# cartesian descent
cur=[js[j] for j in ARM_JOINTS]
jt2,frac=mc.cartesian_path(cur,[top_down_pose(0.17,-0.10,TZ+0.045)])
print('cartesian fraction',frac, 'pts', len(jt2.points) if jt2 else 0)
rclpy.shutdown()
