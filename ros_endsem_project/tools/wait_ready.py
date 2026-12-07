"""Block until the system is ready: supervisor action server up and all scene objects TRACKED.
Usage: wait_ready.py [timeout_s]   (exit 0 ready, 1 timeout)"""
import sys, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from failure_aware_core.common import load_scene
from failure_aware_interfaces.action import ExecuteManipulation
from failure_aware_interfaces.msg import PerceptionArray
T = float(sys.argv[1]) if len(sys.argv) > 1 else 300
rclpy.init(); n = Node('wait_ready'); want = {o['id'] for o in load_scene()['objects']}; seen = {}
n.create_subscription(PerceptionArray, '/perception/objects', lambda m: seen.update({o.id: o.detection_status for o in m.objects}), 5)
ac = ActionClient(n, ExecuteManipulation, '/execute_manipulation'); t0 = time.time()
while time.time() - t0 < T:
    rclpy.spin_once(n, timeout_sec=0.2)
    tracked = {k for k, v in seen.items() if v == 1}
    if ac.server_is_ready() and want <= tracked:
        print(f'ready after {time.time() - t0:.0f} s'); sys.exit(0)
print('NOT ready: supervisor', ac.server_is_ready(), 'missing', sorted(want - {k for k, v in seen.items() if v == 1})); sys.exit(1)
