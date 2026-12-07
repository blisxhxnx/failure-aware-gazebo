#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash

SDF="$HOME/failure_aware_ws/models/mycobot_280_pi_gazebo.sdf"
LAUNCH="$HOME/failure_aware_ws/launch/mycobot_pi_visualize.launch.py"

ign gazebo -r empty.sdf &
GZPID=$!

cleanup() {
    kill "${RVPID:-}" 2>/dev/null || true
    kill "$GZPID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "Waiting for Gazebo..."
READY=0
for i in $(seq 1 45); do
    if ign service -l 2>/dev/null | grep -q '/world/empty/create'; then
        READY=1
        break
    fi
    sleep 2
done

if [ "$READY" -ne 1 ]; then
    echo "Gazebo service unavailable. Keeping Gazebo process alive for diagnosis."
    wait "$GZPID"
    exit
fi

sleep 2
echo "Spawning MyCobot..."
ign service -s /world/empty/create \
  --reqtype ignition.msgs.EntityFactory \
  --reptype ignition.msgs.Boolean \
  --timeout 10000 \
  -r "sdf_filename: \"$SDF\", name: \"mycobot_280_pi\", pose: {position: {z: 0.02}}"

echo "Opening RViz..."
ros2 launch "$LAUNCH" &
RVPID=$!

wait
