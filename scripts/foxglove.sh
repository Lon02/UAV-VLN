#!/usr/bin/env bash
# Headless Foxglove WebSocket bridge for remote visualization (point clouds, TF, RGB, state).
# Keeps onboard ROS 2 strictly localhost-only while streaming subscribed topics to local PC.
set -eo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PORT=8765
DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --replay)
      DOMAIN_ID=228
      shift
      ;;
    --domain)
      DOMAIN_ID="$2"
      shift 2
      ;;
    --port)
      PORT="$2"
      shift 2
      ;;
    -h|--help)
      echo "用法: bash $0 [--replay | --domain <ID>] [--port <PORT>]"
      echo "  默认: ROS_DOMAIN_ID=0 (实机), 端口 8765"
      echo "  --replay: 切到回放域 ROS_DOMAIN_ID=228 (配合 map_replay.sh)"
      exit 0
      ;;
    *)
      echo "未知参数: $1 (使用 --help 查看用法)" >&2
      exit 2
      ;;
  esac
done

export ROS_DOMAIN_ID="$DOMAIN_ID"
export ROS_LOCALHOST_ONLY=1
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1

source /opt/ros/humble/setup.bash
[[ -f "$ROOT/src/platform/fast_lio2/install/local_setup.bash" ]] && \
  source "$ROOT/src/platform/fast_lio2/install/local_setup.bash"
[[ -f "$ROOT/src/engineering/easyplanner/install/local_setup.bash" ]] && \
  source "$ROOT/src/engineering/easyplanner/install/local_setup.bash"

IP="$(hostname -I | awk '{print $1}')"
echo "Foxglove Bridge 启动中 (ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, ROS_LOCALHOST_ONLY=1)"
echo "本地电脑 Foxglove Studio 连接地址: ws://${IP:-192.168.199.115}:${PORT}"

exec ros2 launch foxglove_bridge foxglove_bridge_launch.xml \
  port:="$PORT" address:=0.0.0.0
