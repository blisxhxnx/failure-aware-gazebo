"""graph_planner_node integration test: plan, obstacle appears (via /perception/objects), replan
(LPA* repair), moved start, A* comparison. Run with graph_planner_node running."""
import threading, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Point
from failure_aware_interfaces.action import GraphPlan
from failure_aware_interfaces.msg import PerceptionArray, PerceptionObject
rclpy.init(); n = Node('graph_plan_test')
ex = rclpy.executors.MultiThreadedExecutor(); ex.add_node(n); threading.Thread(target=ex.spin, daemon=True).start()
pub = n.create_publisher(PerceptionArray, '/perception/objects', 5)
ac = ActionClient(n, GraphPlan, '/graph_plan'); assert ac.wait_for_server(timeout_sec=20)
def perceive(objs):
    m = PerceptionArray(); m.header.frame_id = 'world'
    for oid, c, s in objs:
        o = PerceptionObject(id=oid, is_obstacle=True, confidence=0.9, detection_status=PerceptionObject.STATUS_TRACKED)
        o.pose.header.frame_id = 'world'; o.pose.pose.position = Point(x=c[0], y=c[1], z=c[2]); o.pose.pose.orientation.w = 1.0
        o.dimensions.x, o.dimensions.y, o.dimensions.z = s; m.objects.append(o)
    for _ in range(3): pub.publish(m); time.sleep(0.2)
def plan(s, t, algo='lpastar', cmp=True):
    g = GraphPlan.Goal(start_point=Point(x=s[0], y=s[1], z=s[2]), target_point=Point(x=t[0], y=t[1], z=t[2]), algorithm=algo, compare_with_astar=cmp)
    f = ac.send_goal_async(g)
    while not f.done(): time.sleep(0.01)
    r = f.result().get_result_async()
    while not r.done(): time.sleep(0.01)
    return r.result().result
def show(tag, r):
    print(f'{tag:18s} ok={r.success} {r.algorithm_used} wp={len(r.waypoints.poses)} cost={r.path_cost:.3f} len={r.path_length:.3f} '
          f'exp={r.nodes_expanded} {r.planning_duration_ms:.1f}ms reused={r.reused_previous_search} upd={r.vertices_updated} | '
          f'A* exp={r.astar_nodes_expanded} {r.astar_duration_ms:.1f}ms cost={r.astar_path_cost:.3f}', flush=True)
    return r
PICK, PLACE = (0.17, -0.10, 0.85), (0.05, 0.20, 0.85)
ok = []
perceive([])
r0 = show('initial', plan(PICK, PLACE)); ok.append(r0.success and not r0.reused_previous_search)
perceive([('orange_pillar', (0.11, 0.05, 0.85), (0.04, 0.04, 0.20))])   # on the straight pick->place line
r1 = show('pillar appears', plan(PICK, PLACE)); ok.append(r1.success and r1.reused_previous_search and abs(r1.path_cost - r1.astar_path_cost) < 1e-9 and r1.path_cost > r0.path_cost)
r2 = show('moved start', plan((0.15, -0.04, 0.88), PLACE)); ok.append(r2.success and r2.reused_previous_search and abs(r2.path_cost - r2.astar_path_cost) < 1e-9)
r3 = show('A* only', plan(PICK, PLACE, 'astar', False)); ok.append(r3.success and abs(r3.path_cost - r1.path_cost) < 1e-9)
perceive([])
time.sleep(2.5)                                                            # obstacle_lost_timeout
r4 = show('pillar gone', plan(PICK, PLACE)); ok.append(r4.success and abs(r4.path_cost - r0.path_cost) < 1e-9)
r5 = show('goal inside base', plan(PICK, (0.0, 0.0, 0.85))); ok.append(not r5.success)
print(f'{sum(ok)}/{len(ok)} checks passed', ok)
rclpy.shutdown()
