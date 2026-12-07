#!/usr/bin/env bash
# Unit-test suite of all failure_aware packages (no simulator needed). Exit code != 0 on any failure.
set -o pipefail
set +u; source /opt/ros/humble/setup.bash; source $HOME/failure_aware_ws/install/setup.bash; set -u 2>/dev/null || true
SRC=$HOME/ros_endsem_project/src; rc=0; total=0
for p in failure_aware_planning failure_aware_perception failure_aware_monitors failure_aware_recovery failure_aware_core failure_aware_hardware failure_aware_benchmarks; do
  out=$(cd $SRC/$p && PYTHONPATH=.:$PYTHONPATH python3 -m pytest -q test 2>&1 | tail -1); r=$?
  echo "$(printf '%-28s' $p) $out"; [ $r -ne 0 ] && rc=1
  n=$(echo "$out" | grep -oE '^[0-9]+ passed' | grep -oE '[0-9]+'); total=$((total + ${n:-0}))
done
echo "TOTAL passed: $total"; exit $rc
