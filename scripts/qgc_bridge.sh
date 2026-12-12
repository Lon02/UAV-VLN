#!/usr/bin/env bash
# Standalone wireless QGroundControl bridge (for bench PX4 parameter tuning & ULog download
# without launching LiDAR/FAST-LIO). Do NOT run while localization.sh is already running.
set -eo pipefail

FCU_URL="/dev/serial/by-id/usb-3D_Robotics_PX4_FMU_v5.x_0-if00:921600"
GCS_URL="tcp-l://0.0.0.0:5760"
MODE="tcp"

case "${1:-}" in
  ""|tcp)
    PORT="${2:-5760}"
    GCS_URL="tcp-l://0.0.0.0:${PORT}"
    MODE="tcp"
    ;;
  udp)
    TARGET_IP="${2:-}"
    if [[ -z "$TARGET_IP" ]]; then
      echo "用法: bash $0 udp <本地电脑IP> [端口，默认14550]" >&2
      exit 2
    fi
    PORT="${3:-14550}"
    GCS_URL="udp://@${TARGET_IP}:${PORT}"
    MODE="udp"
    ;;
  -h|--help)
    echo "用法:"
    echo "  bash $0 [tcp [端口]]              默认 TCP 监听 5760 (推荐，零空闲发包，QGC 填 NUC IP:5760)"
    echo "  bash $0 udp <本地电脑IP> [端口]   UDP 单播推送到本机 QGC (默认 14550，QGC 自动连接)"
    exit 0
    ;;
  *)
    echo "未知参数: $1 (使用 --help 查看用法)" >&2
    exit 2
    ;;
esac

if pgrep -x mavros_node >/dev/null 2>&1; then
  echo "检测到 MAVROS 已在运行（可能正在运行 localization.sh）。" >&2
  echo "请直接用本地 QGroundControl 连接 NUC TCP 5760 端口，无需重复启动本桥接脚本。" >&2
  exit 1
fi

FCU_DEV="${FCU_URL%:*}"
python3 "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/px4_usb_wake.py" || true
if [[ ! -e "$FCU_DEV" ]]; then
  echo "未检测到飞控 USB 串口: $FCU_DEV" >&2
  echo "请确认 CUAV V5+ 已通过 USB 连接到 NUC 并上电。" >&2
  exit 1
fi

export ROS_DOMAIN_ID=227
export ROS_LOCALHOST_ONLY=1
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash

IP="$(hostname -I | awk '{print $1}')"
echo "远程 QGC 桥接启动中 (FCU: ${FCU_URL})"
if [[ "$MODE" == "tcp" ]]; then
  echo "本地电脑 QGroundControl -> 通讯连接 -> 添加 TCP -> 主机: ${IP:-192.168.199.115}，端口: ${PORT}"
else
  echo "正在向 ${TARGET_IP}:${PORT} 推送 UDP MAVLink，直接打开本地 QGroundControl 即可自动连接。"
fi

exec ros2 run mavros mavros_node --ros-args \
  -p fcu_url:="$FCU_URL" \
  -p gcs_url:="$GCS_URL" \
  -p tgt_system:=1 \
  -p tgt_component:=1 \
  -p plugin_allowlist:="['sys_status', 'command']"
