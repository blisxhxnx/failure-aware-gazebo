# Failure-aware manipulation: trajectory deviation + dynamic obstacle

**Needs:** Ubuntu 22.04 (or WSL Ubuntu 22.04), ROS 2 Humble, git, colcon, internet (to clone mycobot_ros2).

```bash
cd failure_aware_project
bash setup.sh
```

`setup.sh` copies everything into `~/ros_endsem_project` (the source code) and `~/failure_aware_ws` (the colcon workspace). The scripts expect these exact paths. It also recreates the workspace symlinks, clones `elephantrobotics/mycobot_ros2` at the pinned commit with the local fixes applied, and builds.

## Read first
- `ros_endsem_project/docs/ROS2_Structure_Guide_Deviation_Obstacle.pdf`: packages, nodes, topics, services, actions, interfaces, parameters
- `ros_endsem_project/README.md`: architecture, failure detection and recovery
- `ros_endsem_project/RUN_COMMANDS.md`: how to run everything

## Run
```bash
cd ~/failure_aware_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe      # needed on laptops without a working GPU driver in WSL
./run_demo.sh --scenario trajectory_deviation --no-build
./run_demo.sh --scenario dynamic_obstacle --no-build
```
Unit tests: `~/ros_endsem_project/scripts/run_tests.sh`.
