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

# If standalone bench qgc_bridge.sh is holding the FCU USB link, hand it off
# cleanly to localization's built-in MAVROS (which keeps forwarding to QGC).
QGC_PID_FILE="/tmp/uav_qgc_bridge.pid"
if [[ -f "$QGC_PID_FILE" ]]; then
  QGC_PID="$(cat "$QGC_PID_FILE" 2>/dev/null || true)"
  if [[ -n "$QGC_PID" && -r "/proc/$QGC_PID/cmdline" ]] && tr '\0' ' ' < "/proc/$QGC_PID/cmdline" | grep -q "mavros_node"; then
    echo "检测到独立 QGC 桥接 (PID $QGC_PID) 正在运行，正在平滑切换至定位内置 MAVROS（QGC 将自动重连）…"
    kill -INT "$QGC_PID" 2>/dev/null || true
    for _ in $(seq 1 30); do
      kill -0 "$QGC_PID" 2>/dev/null || break
      sleep 0.1
    done
  fi
  rm -f "$QGC_PID_FILE"
fi

python3 "$ROOT/scripts/px4_usb_wake.py" || true
exec python3 -u "$ROOT/src/platform/fast_lio2/src/localization.py" "$@"
