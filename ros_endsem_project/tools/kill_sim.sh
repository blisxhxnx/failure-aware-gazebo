#!/bin/bash
# stop all simulation/ROS processes started for testing (never touches this script's parent shell)
for pat in "ign gazebo" "ros2 launch" "ros2 run" "parameter_bridge" "robot_state_publisher" "move_group" "rviz2" "spawner" "ros_gz_sim" "failure_aware" "ros2 topic" "ros2 control" "_ros2_daemon" "ign topic"; do
  for pid in $(pgrep -f "$pat"); do
    [ "$pid" != "$$" ] && [ "$pid" != "$PPID" ] && kill "$pid" 2>/dev/null
  done
done
sleep 2
for pat in "ign gazebo" "ruby" "move_group" "rviz2"; do pkill -9 -f "$pat" 2>/dev/null; done
exit 0
