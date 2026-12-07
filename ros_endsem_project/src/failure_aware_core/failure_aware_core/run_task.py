#!/usr/bin/env python3
"""Send one ExecuteManipulation task and print feedback/result.

    ros2 run failure_aware_core run_task --target red_cube [--planner astar] [--place 0.05 0.20]
"""
import argparse
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from failure_aware_core.common import STATE_NAMES
from failure_aware_interfaces.action import ExecuteManipulation


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', default='any')
    ap.add_argument('--planner', default='lpastar', choices=['lpastar', 'astar'])
    ap.add_argument('--place', type=float, nargs=2, default=None)
    ap.add_argument('--timeout', type=float, default=1800.0)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    rclpy.init()
    n = Node('run_task', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    ac = ActionClient(n, ExecuteManipulation, '/execute_manipulation')
    if not ac.wait_for_server(timeout_sec=60):
        print('supervisor not available'); return 2
    g = ExecuteManipulation.Goal(target_id=a.target, planner_algorithm=a.planner, retry_allowed=True)
    if a.place:
        g.place_pose.position.x, g.place_pose.position.y = a.place
    last = ['']

    def fb(m):
        f = m.feedback
        s = f'{STATE_NAMES.get(f.current_state, f.current_state)} {f.status_detail} {f.execution_progress * 100:.0f}%'
        if s != last[0]:
            print('  ', s, flush=True)
            last[0] = s
    f = ac.send_goal_async(g, feedback_callback=fb)
    rclpy.spin_until_future_complete(n, f)
    gh = f.result()
    if not gh.accepted:
        print('goal rejected (another task running?)'); return 3
    r = gh.get_result_async()
    rclpy.spin_until_future_complete(n, r, timeout_sec=a.timeout)
    res = r.result().result
    print(f'success={res.success} state={STATE_NAMES.get(res.final_state)} time={res.total_time_s:.1f}s '
          f'failures={res.failures_detected} recoveries={res.recoveries_succeeded} replans={res.total_replans} '
          f'path={res.path_length_m:.3f}m\n{res.message}')
    rclpy.shutdown()
    return 0 if res.success else 1


if __name__ == '__main__':
    sys.exit(main())
