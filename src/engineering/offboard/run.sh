#!/usr/bin/env bash
set -eo pipefail

HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_LOCALHOST_ONLY=1
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR="/tmp/uav-offboard-ros"

case "${1:-node}" in
  node) if [[ $# -gt 0 ]]; then shift; fi ;;
  *) echo 'Usage: run.sh [node [--ros-args ...]]' >&2; exit 2 ;;
esac
exec python3 -u "$HERE/node.py" "$@"
