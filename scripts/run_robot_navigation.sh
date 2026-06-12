#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAV_WS="${ROOT_DIR}/G1Nav2D"
NAV_LAUNCH="${NAV_WS}/src/fastlio2/launch/navigation.launch"
G1_CONTROL="${ROOT_DIR}/unitree_sdk2_python/example/g1/high_level/g1_control.py"
D455_CAPTURE_SCRIPT="${ROOT_DIR}/G1Nav2D/src/ros_map_edit/scripts/capture_d455_tum_rgbd.py"

ROBOT_IP="${ROBOT_IP:-192.168.1.103}"
ROS_MASTER_PORT="${ROS_MASTER_PORT:-11311}"
NETWORK_INTERFACE="${1:-${NETWORK_INTERFACE:-eth1}}"
MAP_YAML="${MAP_YAML:-/home/unitree/hri.yaml}"
MAP_PCD="${MAP_PCD:-${NAV_WS}/src/fastlio2/PCD/map.pcd}"
GROUND_MAP_PCD="${GROUND_MAP_PCD:-${NAV_WS}/src/fastlio2/PCD/ground_map.pcd}"
POSES_JSON_FILE="${POSES_JSON_FILE:-${ROOT_DIR}/hri_point.json}"
D455_COLOR_TOPIC="${D455_COLOR_TOPIC:-/d455/color/image_raw}"
D455_DEPTH_TOPIC="${D455_DEPTH_TOPIC:-/d455/aligned_depth_to_color/image_raw}"
D455_CAMERA_INFO_TOPIC="${D455_CAMERA_INFO_TOPIC:-/d455/color/camera_info}"
D455_FRAME_ID="${D455_FRAME_ID:-d455_color_optical_frame}"

export ROS_MASTER_URI="http://${ROBOT_IP}:${ROS_MASTER_PORT}"
export ROS_IP="${ROBOT_IP}"
unset ROS_HOSTNAME

if [[ -f /opt/ros/noetic/setup.bash ]]; then
    source /opt/ros/noetic/setup.bash
fi
source "${NAV_WS}/devel/setup.bash"

# Allow running the SDK example directly from this checkout even if it was not installed with pip.
export PYTHONPATH="${ROOT_DIR}/unitree_sdk2_python:${PYTHONPATH:-}"

sanitize_map_yaml_nan() {
    if [[ ! -f "${MAP_YAML}" ]]; then
        echo "警告: MAP_YAML 不存在，跳过 NaN 修复: ${MAP_YAML}"
        return
    fi

    local origin_line
    origin_line="$(rg -n "^[[:space:]]*origin:[[:space:]]*\\[[^]]*\\]" "${MAP_YAML}" -m 1 || true)"
    if [[ -z "${origin_line}" ]]; then
        return
    fi

    if [[ "${origin_line}" =~ [Nn][Aa][Nn] ]]; then
        echo "检测到地图 origin 含 NaN，自动修复为 0.0: ${MAP_YAML}"
        sed -Ei 's/^([[:space:]]*origin:[[:space:]]*\[[[:space:]]*[^,]+,[[:space:]]*[^,]+,[[:space:]]*)[Nn][Aa][Nn]([[:space:]]*\].*)$/\10.0\2/' "${MAP_YAML}"
        echo "修复后 origin: $(rg "^[[:space:]]*origin:[[:space:]]*\\[[^]]*\\]" "${MAP_YAML}" -m 1 || true)"
    fi
}

cleanup() {
    local exit_code=$?
    trap - INT TERM EXIT
    if [[ -n "${D455_PID:-}" ]] && kill -0 "${D455_PID}" 2>/dev/null; then
        kill "${D455_PID}" 2>/dev/null || true
    fi
    if [[ -n "${CONTROL_PID:-}" ]] && kill -0 "${CONTROL_PID}" 2>/dev/null; then
        kill "${CONTROL_PID}" 2>/dev/null || true
    fi
    if [[ -n "${NAV_PID:-}" ]] && kill -0 "${NAV_PID}" 2>/dev/null; then
        kill "${NAV_PID}" 2>/dev/null || true
    fi
    wait 2>/dev/null || true
    exit "${exit_code}"
}
trap cleanup INT TERM EXIT

echo "ROS_MASTER_URI=${ROS_MASTER_URI}"
echo "ROS_IP=${ROS_IP}"
echo "MAP_YAML=${MAP_YAML}"
echo "MAP_PCD=${MAP_PCD}"
echo "GROUND_MAP_PCD=${GROUND_MAP_PCD}"
echo "POSES_JSON_FILE=${POSES_JSON_FILE}"
sanitize_map_yaml_nan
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
echo "启动导航: ${NAV_LAUNCH} rviz:=false map_yaml:=${MAP_YAML}"
roslaunch "${NAV_LAUNCH}" rviz:=false map_yaml:="${MAP_YAML}" map_pcd:="${MAP_PCD}" ground_map_pcd:="${GROUND_MAP_PCD}" poses_json_file:="${POSES_JSON_FILE}" &
NAV_PID=$!

echo "等待 ROS master 可用..."
for _ in {1..30}; do
    if rostopic list >/dev/null 2>&1; then
        break
    fi
    sleep 1
done

if ! rostopic list >/dev/null 2>&1; then
    echo "ROS master 未在 30 秒内可用，请检查导航 launch 输出。"
    exit 1
fi

echo "启动 G1 控制: ${G1_CONTROL} ${NETWORK_INTERFACE}"
python3 "${G1_CONTROL}" "${NETWORK_INTERFACE}" &
CONTROL_PID=$!

wait -n "${NAV_PID}" "${CONTROL_PID}"
