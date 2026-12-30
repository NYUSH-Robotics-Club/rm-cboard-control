#!/usr/bin/env bash
# 一键启动哨兵局域网网页遥控（底盘 + 云台）。
# 用法：./scripts/teleop.sh [额外传给 sentry_web_teleop.py 的参数，如 --web-port 8800]
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f /opt/ros/humble/setup.bash ]]; then
    set +u
    source /opt/ros/humble/setup.bash
    set -u
fi

# 优先使用可同时导入 serial 与 rclpy 的系统 Python（ROS 2 Humble 需要 Python 3.10 发布 /sentry/minor_yaw_rad）
if /usr/bin/python3 -c "import serial, rclpy" >/dev/null 2>&1; then
    PYTHON="/usr/bin/python3"
elif [[ -x "${REPO_DIR}/.venv/bin/python" ]]; then
    PYTHON="${REPO_DIR}/.venv/bin/python"
else
    PYTHON="python3"
fi

PORT_ARGS=()
# 若用户未显式指定 --port / --dry-run，优先匹配 C 板 USB CDC 持久化路径（避免与 ST-Link VCP 混淆）
HAS_PORT_OR_DRY=0
for arg in "$@"; do
    case "${arg}" in
        --port|--port=*|--dry-run) HAS_PORT_OR_DRY=1 ;;
    esac
done

if [[ ${HAS_PORT_OR_DRY} -eq 0 ]]; then
    shopt -s nullglob
    CDC_PORTS=(/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_*-if00)
    shopt -u nullglob
    if [[ ${#CDC_PORTS[@]} -ge 1 ]]; then
        PORT_ARGS=(--port "${CDC_PORTS[0]}")
    fi
fi

exec "${PYTHON}" -u "${REPO_DIR}/scripts/sentry_web_teleop.py" \
    "${PORT_ARGS[@]}" \
    --bind 0.0.0.0 \
    --web-port 8799 \
    --rate 50 \
    --heartbeat-timeout 0.8 \
    --radar-link /tmp/nyush-rm-sentry-radar \
    "$@"
