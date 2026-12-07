#!/usr/bin/env bash
# Clean shutdown of every process started by run_demo.sh / the launch files.
# Never signals itself or any ANCESTOR (the calling shell may contain the same words in its command line).
set -u
PATTERNS=("ros2 launch failure_aware_bringup" "scenario_runner" "run_task" "ign gazebo" "parameter_bridge"
          "robot_state_publisher" "move_group" "rviz2" "controller_manager/spawner" "clock_throttle"
          "failure_aware_ws/install/failure_aware_[a-z_]*/lib" "ros2 run failure_aware")
declare -A SKIP; p=$$
while [ -n "$p" ] && [ "$p" -gt 1 ]; do SKIP[$p]=1; p=$(awk '{print $4}' /proc/$p/stat 2>/dev/null); done
signal_all() {
  for pat in "${PATTERNS[@]}"; do
    for pid in $(pgrep -f "$pat"); do [ -z "${SKIP[$pid]:-}" ] && kill "-$1" "$pid" 2>/dev/null; done
  done
}
echo "[stop_demo] SIGINT (graceful)"; signal_all INT; sleep 4
echo "[stop_demo] SIGTERM"; signal_all TERM; sleep 2
signal_all KILL
for pid in $(pgrep -f "ruby.*ign|ign gazebo"); do [ -z "${SKIP[$pid]:-}" ] && kill -9 "$pid" 2>/dev/null; done
left=0
for pid in $(pgrep -f "ign gazebo|move_group|failure_aware_ws/install/failure_aware_"); do [ -z "${SKIP[$pid]:-}" ] && left=$((left+1)); done
echo "[stop_demo] done (${left} leftover processes)"
exit 0
