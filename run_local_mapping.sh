#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAPPING_RVIZ_CONFIG="${SCRIPT_DIR}/mapping.rviz"
FALLBACK_RVIZ_CONFIG="${SCRIPT_DIR}/localize.rviz"
RVIZ_CONFIG_OVERRIDE="${RVIZ_CONFIG:-${2:-}}"
D455_CAPTURE_SCRIPT="${SCRIPT_DIR}/G1Nav2D/src/ros_map_edit/scripts/capture_d455_tum_rgbd.py"

ROBOT_IP="${ROBOT_IP:-192.168.1.103}"
ROS_MASTER_PORT="${ROS_MASTER_PORT:-11311}"
LOCAL_IP="${1:-${LOCAL_IP:-${ROS_IP:-}}}"
D455_COLOR_TOPIC="${D455_COLOR_TOPIC:-/d455/color/image_raw}"
D455_DEPTH_TOPIC="${D455_DEPTH_TOPIC:-/d455/aligned_depth_to_color/image_raw}"
D455_CAMERA_INFO_TOPIC="${D455_CAMERA_INFO_TOPIC:-/d455/color/camera_info}"
D455_FRAME_ID="${D455_FRAME_ID:-d455_color_optical_frame}"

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

cleanup() {
    local exit_code=$?
    trap - INT TERM EXIT
    if [[ -n "${D455_PID:-}" ]] && kill -0 "${D455_PID}" 2>/dev/null; then
        kill "${D455_PID}" 2>/dev/null || true
    fi
    exit "${exit_code}"
}
trap cleanup INT TERM EXIT

echo "ROS_MASTER_URI=${ROS_MASTER_URI}"
echo "ROS_IP=${ROS_IP}"
if [[ -f "${D455_CAPTURE_SCRIPT}" ]]; then
    echo "启动 D455 图像实时发布: ${D455_CAPTURE_SCRIPT}"
    env -u ROS_HOSTNAME \
        ROS_MASTER_URI="http://${ROBOT_IP}:${ROS_MASTER_PORT}" \
        ROS_IP="${ROBOT_IP}" \
        python3 "${D455_CAPTURE_SCRIPT}" \
            --ros-publish --no-save --until-q \
            --color-topic "${D455_COLOR_TOPIC}" \
            --depth-topic "${D455_DEPTH_TOPIC}" \
            --camera-info-topic "${D455_CAMERA_INFO_TOPIC}" \
            --frame-id "${D455_FRAME_ID}" &
    D455_PID=$!
else
    echo "警告: 未找到 D455 采集脚本，跳过图像发布: ${D455_CAPTURE_SCRIPT}"
fi

if [[ -n "${RVIZ_CONFIG}" ]]; then
    echo "启动建图可视化 RViz: ${RVIZ_CONFIG}"
    rviz -d "${RVIZ_CONFIG}"
else
    echo "启动建图可视化 RViz: 默认界面"
    rviz
fi