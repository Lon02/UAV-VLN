#!/usr/bin/env bash
# Handheld mapping/boundary recording only. Localization must already be running.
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
export ROS_LOG_DIR=/tmp/uav-map-record-ros
exec python3 -u "$ROOT/src/engineering/easyplanner/map_record.py"
