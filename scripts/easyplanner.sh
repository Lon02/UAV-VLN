#!/usr/bin/env bash
# REAL FLIGHT: point-cloud avoidance, camera/RViz and recording, then 0.2 m takeoff.
# Same entry for empty, single-obstacle and multiple-obstacle scenes.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_LOCALHOST_ONLY=1
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
if [[ ! -f "$ROOT/src/engineering/easyplanner/install/local_setup.bash" ]]; then
  echo '请先编译 src/engineering/easyplanner，见该目录 README.md。' >&2
  exit 1
fi
source "$ROOT/src/engineering/easyplanner/install/local_setup.bash"
export ROS_LOG_DIR=/tmp/uav-easyplanner-mission-ros
exec python3 -u "$ROOT/src/engineering/offboard/easyplanner.py" --obstacles "$@"
