#!/usr/bin/env bash
# REAL FLIGHT: localization must already be running at the agreed start/heading.
# Take off 0.2 m -> geometric exploration + detection -> approach -> stable 2 s -> Land.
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
if [[ ! -x "$ROOT/src/engineering/perception/.venv/bin/python" ]]; then
  echo '感知环境未安装，请先运行 src/engineering/perception/setup.sh。' >&2
  exit 1
fi
source "$ROOT/src/engineering/perception/env.sh"
export ROS_LOG_DIR=/tmp/uav-object-search-mission-ros

# Reuse the single mission owner: camera/model, map/planner, displays, recorder
# and Offboard share the established startup/handover/cleanup path.
exec /usr/bin/python3 -u "$ROOT/src/engineering/offboard/easyplanner.py" \
  --obstacles --object-target box --search-object \
  --record-root "$ROOT/src/engineering/object_search/log" "$@"
