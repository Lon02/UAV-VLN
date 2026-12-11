#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_LOCALHOST_ONLY=1
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
if [[ ! -f "$HERE/install/local_setup.bash" ]]; then
  echo 'Planner is not built. See src/engineering/easyplanner/README.md.' >&2
  exit 1
fi
source "$HERE/install/local_setup.bash"
export ROS_LOG_DIR=/tmp/uav-easyplanner-ros
if [[ "${1:-}" == "--obstacles" ]]; then
  shift
  exec ros2 launch ego_planner obstacles.launch.py "$@"
fi
if [[ "${1:-}" == "--rviz" ]]; then
  shift
  exec ros2 launch ego_planner point_test.launch.py "$@"
fi
exec ros2 run ego_planner planner_node --ros-args \
  --params-file "$HERE/config/planner.yaml" --params-file "$HERE/config/scene.yaml" "$@"
