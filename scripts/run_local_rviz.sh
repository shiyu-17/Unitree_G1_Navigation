#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAV_WS="${ROOT_DIR}/G1Nav2D"
RVIZ_CONFIG="${NAV_WS}/src/fastlio2/rviz/localize.rviz"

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
    echo "无法自动识别本地 IP，请用以下方式指定："
    echo "  $0 192.168.1.xxx"
    echo "或："
    echo "  LOCAL_IP=192.168.1.xxx $0"
    exit 1
fi

export ROS_MASTER_URI="http://${ROBOT_IP}:${ROS_MASTER_PORT}"
export ROS_IP="${LOCAL_IP}"
unset ROS_HOSTNAME

if [[ -f /opt/ros/noetic/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/noetic/setup.bash
fi
if [[ -f "${NAV_WS}/devel/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${NAV_WS}/devel/setup.bash"
fi

echo "ROS_MASTER_URI=${ROS_MASTER_URI}"
echo "ROS_IP=${ROS_IP}"
echo "启动 RViz: ${RVIZ_CONFIG}"
rviz -d "${RVIZ_CONFIG}"
