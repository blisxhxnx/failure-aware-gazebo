import rclpy, time, math, sys
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration
J=['joint2_to_joint1','joint3_to_joint2','joint4_to_joint3','joint5_to_joint4','joint6_to_joint5','joint6output_to_joint6']
rclpy.init(); n=Node('jtc_test'); n.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
js={}
def cb(m):
    for a,b in zip(m.name,m.position): js[a]=b
n.create_subscription(JointState,'/joint_states',cb,10)
ac=ActionClient(n,FollowJointTrajectory,'/arm_group_controller/follow_joint_trajectory'); ac.wait_for_server(timeout_sec=20)
t0=time.time()
while len(js)<6 and time.time()-t0<10: rclpy.spin_once(n,timeout_sec=0.1)
start=[js[j] for j in J]; print('start',[round(x,3) for x in start])
tgt=[0.5,-0.3,-0.9,-0.8,0.3,0.4]
g=FollowJointTrajectory.Goal(); g.trajectory.joint_names=J
N=40; T=4.0
for i in range(1,N+1):
    s=i/N; s=3*s*s-2*s*s*s; p=JointTrajectoryPoint(); p.positions=[a+(b-a)*s for a,b in zip(start,tgt)]
    t=T*i/N; p.time_from_start=Duration(sec=int(t),nanosec=int((t%1)*1e9)); g.trajectory.points.append(p)
f=ac.send_goal_async(g); rclpy.spin_until_future_complete(n,f); gh=f.result(); 
tstart=n.get_clock().now().nanoseconds*1e-9; maxe=0
r=gh.get_result_async()
while not r.done():
    rclpy.spin_once(n,timeout_sec=0.02)
    t=n.get_clock().now().nanoseconds*1e-9-tstart
    s=min(max(t/T,0),1); s=3*s*s-2*s*s*s
    e=max(abs(js[j]-(a+(b-a)*s)) for j,a,b in zip(J,start,tgt)); maxe=max(maxe,e)
print('result',r.result().result.error_code,'max tracking err rad',round(maxe,4))
for _ in range(20): rclpy.spin_once(n,timeout_sec=0.05)
print('final err',[round(js[j]-b,4) for j,b in zip(J,tgt)])
