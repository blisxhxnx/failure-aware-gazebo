#!/usr/bin/env bash
# Reproducible benchmark suite.
#   1. offline A* vs LPA* replanning (no simulator running -> undisturbed timings)
#   2. the scenarios (normal, trajectory_deviation, dynamic_obstacle) WITH failure-aware recovery
#   3. the same scenarios WITHOUT recovery (recovery manager disabled; detection still runs, supervisor fail-stops)
#   4. figures + results/benchmark_summary.md
# Usage: scripts/run_benchmarks.sh [REPEATS=2] [SEEDS=30] [REPEATS_WITHOUT_RECOVERY=1]
set -eo pipefail
REP=${1:-2}; SEEDS=${2:-30}; REP_BASE=${3:-1}
WS=$HOME/failure_aware_ws; RES=$HOME/ros_endsem_project/results; TOOLS=$HOME/ros_endsem_project/tools
set +u; source /opt/ros/humble/setup.bash; source $WS/install/setup.bash; set -u 2>/dev/null || true
$WS/stop_demo.sh >/dev/null 2>&1 || true
echo "[bench] 1/4 planning benchmark ($SEEDS seeds)"
ros2 run failure_aware_benchmarks benchmark_runner --seeds "$SEEDS" --events 12 --out "$RES/benchmarks/planning.csv"
run_set() {   # $1 = label dir, $2 = recovery true|false, $3 = repeats
  echo "[bench] scenarios with recovery=$2 (x$3)"
  rm -rf "$RES/$1"; mkdir -p "$RES/$1"
  ros2 launch failure_aware_bringup simulation.launch.py headless:=true recovery:=$2 > "$RES/$1/launch.log" 2>&1 &
  python3 $TOOLS/wait_ready.py 400
  for s in normal trajectory_deviation dynamic_obstacle; do
    ros2 run failure_aware_sim_scenarios scenario_runner --scenario $s --repeat "$3" --out "$RES/$1" || true
  done
  $WS/stop_demo.sh >/dev/null 2>&1 || true
}
run_set scenarios_recovery true "$REP"
run_set scenarios_norecovery false "$REP_BASE"
echo "[bench] 4/4 plots"
ros2 run failure_aware_benchmarks plot_benchmarks --dir "$RES"
