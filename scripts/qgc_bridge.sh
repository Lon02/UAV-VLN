#!/usr/bin/env bash
# Standalone wireless QGroundControl bridge (for bench PX4 parameter tuning & ULog download
# when localization.sh is NOT running). While localization.sh IS running, its built-in
# MAVROS already shares the USB link and forwards UDP 14550 to QGC simultaneously.
set -eo pipefail

FCU_URL="/dev/serial/by-id/usb-3D_Robotics_PX4_FMU_v5.x_0-if00:921600"
DEFAULT_QGC_IP="${QGC_IP:-192.168.199.199}"
PID_FILE="/tmp/uav_qgc_bridge.pid"
MODE="udp"
TARGET_IP="$DEFAULT_QGC_IP"
PORT="14550"

case "${1:-}" in
  "")
    MODE="udp"
    ;;
  udp)
    TARGET_IP="${2:-$DEFAULT_QGC_IP}"
    PORT="${3:-14550}"
    MODE="udp"
    ;;
  tcp)
    PORT="${2:-5760}"
    MODE="tcp"
    ;;
  -h|--help)
    echo "用法:"
    echo "  bash $0 [udp [本地电脑IP] [端口]]  默认 UDP 单播推送到 ${DEFAULT_QGC_IP}:14550（打开 QGC 自动连接）"
    echo "  bash $0 tcp [端口]                TCP 监听模式（默认 5760，需在本地电脑关闭系统代理后手动添加 TCP 连接）"
    echo "说明: localization.sh 运行期间已自带同步转发给 QGC，无需再启动本脚本；"
    echo "      若本脚本正在运行，启动 localization.sh 会自动接管 USB 并保持 QGC 在线。"
    exit 0
    ;;
  *)
    # Allow shorthand: bash qgc_bridge.sh 192.168.199.123
    if [[ "$1" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
      TARGET_IP="$1"
      PORT="${2:-14550}"
      MODE="udp"
    else
      echo "未知参数: $1 (使用 --help 查看用法)" >&2
      exit 2
    fi
    ;;
esac

if [[ "$MODE" == "udp" ]]; then
  GCS_URL="udp://@${TARGET_IP}:${PORT}"
else
  GCS_URL="tcp-l://0.0.0.0:${PORT}"
fi

if pgrep -x mavros_node >/dev/null 2>&1; then
  echo "检测到 MAVROS 已在运行（定位或 QGC 桥接已在工作）。" >&2
  echo "定位运行期间已同步向 QGC (${DEFAULT_QGC_IP}:14550) 转发 MAVLink，直接打开本地 QGroundControl 即可查看。" >&2
  exit 0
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
if [[ "$MODE" == "udp" ]]; then
  echo "正在向 ${TARGET_IP}:${PORT} 推送 UDP MAVLink，直接打开本地电脑 QGroundControl 即可自动连接。"
else
  echo "本地电脑 QGroundControl -> 通讯连接 -> 添加 TCP -> 主机: ${IP:-192.168.199.115}，端口: ${PORT}"
fi

echo $$ > "$PID_FILE"
exec /opt/ros/humble/lib/mavros/mavros_node --ros-args \
  -p fcu_url:="$FCU_URL" \
  -p gcs_url:="$GCS_URL" \
  -p tgt_system:=1 \
  -p tgt_component:=1 \
  -p plugin_allowlist:="['sys_status', 'command', 'param']"
