#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_LOCALHOST_ONLY=1
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source "$ROOT/src/platform/livox_driver2/install/ros/local_setup.bash"
source "$ROOT/src/platform/fast_lio2/install/local_setup.bash"
export LD_LIBRARY_PATH="$ROOT/src/platform/livox_driver2/install/sdk/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_LOG_DIR="$ROOT/src/platform/fast_lio2/log/ros"
mkdir -p "$ROS_LOG_DIR"

python3 "$ROOT/scripts/px4_usb_wake.py" || true
exec python3 -u "$ROOT/src/platform/fast_lio2/src/localization.py" "$@"
