#!/usr/bin/env bash
# One-command demonstration of the failure-aware myCobot 280 Pi system (Gazebo simulation).
#
#   ./run_demo.sh                                   # normal pick-and-place, Gazebo GUI + RViz
#   ./run_demo.sh --scenario trajectory_deviation   # normal | trajectory_deviation | dynamic_obstacle |
#                                                   # all | none (just bring the system up)
#   ./run_demo.sh --scenario all --repeat 3 --headless --no-rviz --exit
#   ./stop_demo.sh                                  # clean shutdown
set -eo pipefail
WS="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
[ -f "$WS/../failure_aware_ws/src/failure_aware_core/package.xml" ] && WS="$(cd "$WS/../failure_aware_ws" && pwd)"
[ -d "$WS/src/failure_aware_core" ] || WS="$HOME/failure_aware_ws"
SCN=normal; HEADLESS=false; RVIZ=true; SHADOWS=false; REPEAT=1; EXIT_AFTER=false; BUILD=auto
while [ $# -gt 0 ]; do case "$1" in
  --scenario) SCN="$2"; shift 2;; --headless) HEADLESS=true; shift;; --no-rviz) RVIZ=false; shift;;
  --repeat) REPEAT="$2"; shift 2;; --pretty) SHADOWS=true; shift;; --exit) EXIT_AFTER=true; shift;; --build) BUILD=always; shift;;
  --no-build) BUILD=never; shift;; -h|--help) sed -n 2,10p "$0"; exit 0;;
  *) echo "unknown option $1"; exit 2;; esac; done
case "$SCN" in normal|trajectory_deviation|dynamic_obstacle|all|none) ;;
  *) echo "unknown scenario '$SCN'"; exit 2;; esac
LOG="$HOME/.ros/failure_aware_logs/$(date +%Y%m%d_%H%M%S)_$SCN"; mkdir -p "$LOG"
say() { echo -e "\033[1;36m[run_demo]\033[0m $*"; }
cleanup() { say "shutting down"; "$WS/stop_demo.sh" >/dev/null 2>&1 || true; }

# 1-2. environment
set +u; source /opt/ros/humble/setup.bash; set -u 2>/dev/null || true
cd "$WS"
# 3. dependencies
say "checking dependencies"
missing=()
for p in moveit_ros_move_group moveit_kinematics moveit_planners_ompl ros_gz_sim ros_gz_bridge gz_ros2_control \
         joint_trajectory_controller cv_bridge message_filters xacro robot_state_publisher; do
  ros2 pkg prefix "$p" >/dev/null 2>&1 || missing+=("$p"); done
command -v ign >/dev/null || missing+=("ignition-gazebo (ign)")
python3 -c "import cv2, numpy, yaml, scipy" 2>/dev/null || missing+=("python3-opencv/numpy/yaml/scipy")
if ldd /opt/ros/humble/lib/libmoveit_kdl_kinematics_plugin.so 2>/dev/null | grep -q "not found"; then
  missing+=("consistent MoveIt (run: sudo apt install --only-upgrade 'ros-humble-moveit*')"); fi
if [ ${#missing[@]} -gt 0 ]; then echo "missing: ${missing[*]}"; exit 1; fi
# 4. build if needed
need_build=false
[ -f install/failure_aware_core/lib/failure_aware_core/supervisor_node ] || need_build=true
[ -f install/failure_aware_tools/lib/failure_aware_tools/clock_throttle ] || need_build=true
if [ "$BUILD" = always ] || { [ "$BUILD" = auto ] && $need_build; }; then
  say "building workspace (log: $LOG/build.log)"
  colcon build --symlink-install --packages-up-to failure_aware_bringup > "$LOG/build.log" 2>&1 \
    || { tail -30 "$LOG/build.log"; exit 1; }
fi
set +u; source install/setup.bash; set -u 2>/dev/null || true
# 5. validate the robot description
say "validating robot description"
python3 - <<'PY' > "$LOG/robot.urdf"
from failure_aware_bringup import launch_common as lc
print(lc.robot_description_xml(use_sim=True))
PY
check_urdf "$LOG/robot.urdf" > "$LOG/check_urdf.txt" 2>&1 || { cat "$LOG/check_urdf.txt"; exit 1; }
say "URDF OK: $(grep -c 'child(' "$LOG/check_urdf.txt" || true) child links, root link '$(grep -m1 'root Link' "$LOG/check_urdf.txt" | awk '{print $3}')'"
# 6. stale processes / ports
if pgrep -fa "[i]gn gazebo|[m]ove_group|failure_aware_ws/install/failure_aware_" >/dev/null; then
  say "stopping a previous instance"; "$WS/stop_demo.sh" >/dev/null 2>&1 || true; fi
ros2 daemon stop >/dev/null 2>&1 || true
trap cleanup INT TERM
# 7-15. Gazebo + robot + controllers + MoveIt + perception + planning + monitors + recovery + supervisor (+ RViz)
say "starting simulation (headless=$HEADLESS rviz=$RVIZ) -- logs in $LOG"
ros2 launch failure_aware_bringup simulation.launch.py headless:=$HEADLESS rviz:=$RVIZ shadows:=$SHADOWS > "$LOG/launch.log" 2>&1 &
LPID=$!
python3 "$WS/../ros_endsem_project/tools/wait_ready.py" 400 2>/dev/null || python3 "$HOME/ros_endsem_project/tools/wait_ready.py" 400 \
  || { say "system did not become ready (see $LOG/launch.log)"; cleanup; exit 1; }
say "system ready"
# 16. scenario
RC=0
if [ "$SCN" != none ]; then
  say "running scenario '$SCN' x$REPEAT"
  ros2 run failure_aware_sim_scenarios scenario_runner --scenario "$SCN" --repeat "$REPEAT" \
      --out "$LOG/results" 2>&1 | tee "$LOG/scenario.log" | grep --line-buffered -E "=====|PASS|FAIL|summary" || true
  RC=${PIPESTATUS[0]}
  say "results: $LOG/results/scenarios.csv"
fi
if $EXIT_AFTER; then cleanup; exit $RC; fi
say "system keeps running -- Ctrl-C (or ./stop_demo.sh) to stop"
wait $LPID || true
