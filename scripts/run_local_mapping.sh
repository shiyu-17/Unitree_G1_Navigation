#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAPPING_RVIZ_CONFIG="${SCRIPT_DIR}/mapping.rviz"
FALLBACK_RVIZ_CONFIG="${SCRIPT_DIR}/localize.rviz"
RVIZ_CONFIG_OVERRIDE="${RVIZ_CONFIG:-${2:-}}"

ROBOT_IP="${ROBOT_IP:-192.168.1.103}"
ROS_MASTER_PORT="${ROS_MASTER_PORT:-11311}"
LOCAL_IP="${1:-${LOCAL_IP:-${ROS_IP:-}}}"

detect_local_ip() {
    ip -4 route get "${ROBOT_IP}" 2>/dev/null | awk '{
        for (i = 1; i <= NF; i++) {
            if ($i == "src") {
                print $(i + 1)
                exit
            }
        }
    }'
}

if [[ -z "${LOCAL_IP}" ]]; then
    LOCAL_IP="$(detect_local_ip || true)"
fi

if [[ -z "${LOCAL_IP}" ]]; then
    echo "无法自动识别本机 IP，请手动指定："
    echo "  $0 192.168.1.xxx"
    echo "或："
    echo "  LOCAL_IP=192.168.1.xxx $0"
    exit 1
fi

if [[ -n "${RVIZ_CONFIG_OVERRIDE}" ]]; then
    if [[ ! -f "${RVIZ_CONFIG_OVERRIDE}" ]]; then
        echo "指定的 RViz 配置文件不存在: ${RVIZ_CONFIG_OVERRIDE}"
        exit 1
    fi
    RVIZ_CONFIG="${RVIZ_CONFIG_OVERRIDE}"
elif [[ -f "${MAPPING_RVIZ_CONFIG}" ]]; then
    RVIZ_CONFIG="${MAPPING_RVIZ_CONFIG}"
elif [[ -f "${FALLBACK_RVIZ_CONFIG}" ]]; then
    RVIZ_CONFIG="${FALLBACK_RVIZ_CONFIG}"
else
    RVIZ_CONFIG=""
    echo "未找到预设 RViz 配置文件，将启动空白 RViz。"
fi

export ROS_MASTER_URI="http://${ROBOT_IP}:${ROS_MASTER_PORT}"
export ROS_IP="${LOCAL_IP}"
unset ROS_HOSTNAME

if [[ -f /opt/ros/noetic/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/noetic/setup.bash
fi

echo "ROS_MASTER_URI=${ROS_MASTER_URI}"
echo "ROS_IP=${ROS_IP}"

if [[ -n "${RVIZ_CONFIG}" ]]; then
    echo "启动建图可视化 RViz: ${RVIZ_CONFIG}"
    rviz -d "${RVIZ_CONFIG}"
else
    echo "启动建图可视化 RViz: 默认界面"
    rviz
fi