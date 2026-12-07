#!/usr/bin/env python3
"""Both failure monitors (trajectory deviation + dynamic obstacle) in ONE process / executor (saves a Python
process of idle CPU on the 2-CPU VM). Node names, topics and services are identical to the standalone executables."""
import rclpy
from rclpy.executors import MultiThreadedExecutor

from failure_aware_monitors.deviation_monitor_node import DeviationMonitor
from failure_aware_monitors.dynamic_obstacle_monitor_node import DynamicObstacleMonitor


def main(args=None):
    rclpy.init(args=args)
    nodes = [DeviationMonitor(), DynamicObstacleMonitor()]
    ex = MultiThreadedExecutor(num_threads=4)
    for n in nodes:
        ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        for n in nodes:
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
