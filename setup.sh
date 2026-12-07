#!/usr/bin/env bash
# One-time setup: puts the project in $HOME (the scripts expect these paths),
# fetches mycobot_ros2 at the exact commit used, re-applies local fixes, and builds.
# Requires: Ubuntu 22.04 + ROS 2 Humble (/opt/ros/humble), git, colcon.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"

for d in ros_endsem_project failure_aware_ws; do
  if [ -e "$HOME/$d" ]; then echo "ERROR: ~/$d already exists. Move it aside first."; exit 1; fi
done

cp -r "$HERE/ros_endsem_project" "$HOME/"
cp -r "$HERE/failure_aware_ws" "$HOME/"

# Workspace src entries are symlinks to the project packages (source of truth)
mkdir -p "$HOME/failure_aware_ws/src"
for pkg in "$HOME"/ros_endsem_project/src/failure_aware_*; do
  ln -s "$pkg" "$HOME/failure_aware_ws/src/$(basename "$pkg")"
done
for f in README.md RUN_COMMANDS.md ACCEPTANCE_REPORT.md; do
  ln -sf "$HOME/ros_endsem_project/$f" "$HOME/failure_aware_ws/$f"
done
ln -s "$HOME/ros_endsem_project/scripts/run_demo.sh" "$HOME/failure_aware_ws/run_demo.sh"
ln -s "$HOME/ros_endsem_project/scripts/stop_demo.sh" "$HOME/failure_aware_ws/stop_demo.sh"

# Upstream myCobot packages at the pinned commit + local changes
cd "$HOME/failure_aware_ws/src"
git clone -b humble https://github.com/elephantrobotics/mycobot_ros2.git
cd mycobot_ros2
git checkout "$(cat "$HERE/mycobot_ros2_local/COMMIT")"
git apply "$HERE/mycobot_ros2_local/local_changes.patch"
cp -r "$HERE/mycobot_ros2_local/untracked/." .

cd "$HOME/failure_aware_ws"
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y || echo "WARN: rosdep had issues, check above"
colcon build --symlink-install

# Gazebo model resolves meshes from the installed mycobot_description
ln -sfn "$HOME/failure_aware_ws/install/mycobot_description/share/mycobot_description/urdf" \
  "$HOME/failure_aware_ws/gazebo_models/mycobot_description/urdf"

echo
echo "Done. Next: read ~/ros_endsem_project/docs/ROS2_Structure_Guide_Deviation_Obstacle.pdf"
echo "Sanity check: ~/ros_endsem_project/scripts/run_tests.sh   (expect 66 passed)"
