# Launch / stop commands (exact)

All commands from a root terminal in WSL Ubuntu 22.04 (`wsl -d Ubuntu-22.04 -u root`).
On this laptop Gazebo needs software rendering: run `export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` first. The workspace is `~/failure_aware_ws`; the source of truth is `~/ros_endsem_project/src`
(`~/failure_aware_ws/src/failure_aware_*` are symlinks to it).

## One-command demo (recommended)
```bash
cd ~/failure_aware_ws
./run_demo.sh --scenario trajectory_deviation   # Gazebo GUI + RViz; arm pushed -> detect -> stop -> re-plan
./run_demo.sh --scenario dynamic_obstacle       # Gazebo GUI + RViz; pillar on the route -> stop -> LPA* re-plan
./run_demo.sh --scenario normal                 # normal | trajectory_deviation | dynamic_obstacle | all | none
./run_demo.sh --scenario all --headless --no-rviz --exit     # unattended, exits when done
./stop_demo.sh                                  # clean shutdown of everything (or Ctrl-C in the run_demo terminal)
```
Logs and per-run results: `~/.ros/failure_aware_logs/<date_time>_<scenario>/` (launch.log, results/scenarios.csv).

## Manual launch
```bash
cd ~/failure_aware_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch failure_aware_bringup simulation.launch.py [headless:=true] [rviz:=true] [shadows:=true]   # terminal 1
ros2 run failure_aware_core run_task --target red_cube                                                 # terminal 2
ros2 run failure_aware_sim_scenarios scenario_runner --scenario <name> [--repeat N]                   # terminal 2
./stop_demo.sh                                                                                         # stop
```

## Build
```bash
cd ~/failure_aware_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to failure_aware_bringup
```

## Tests and benchmarks
```bash
~/ros_endsem_project/scripts/run_tests.sh               # unit tests
~/ros_endsem_project/scripts/run_benchmarks.sh 2 30 1   # planning + scenarios with/without recovery + plots (~1 h)
python3 ~/ros_endsem_project/tools/make_acceptance_report.py
```

## Hardware (physical myCobot 280 Pi, see README section 19)
```bash
ros2 launch failure_aware_bringup hardware.launch.py backend:=serial port:=/dev/ttyAMA0 baud:=1000000   # or backend:=mock
#   options: speed_percent:=30 pump_mode:=atom|gpio rgb_topic:=... depth_topic:=... info_topic:=... rviz:=true
ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: true}"
```

## Documentation
`docs/ROS2_Structure_Guide_Deviation_Obstacle.pdf`: packages, nodes, topics, services, actions, interfaces and
parameters used for the two failure types (trajectory deviation, dynamic obstacle).
