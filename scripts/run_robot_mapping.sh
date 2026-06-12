#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAV_WS="${ROOT_DIR}/G1Nav2D"

if [[ -f /opt/ros/noetic/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/noetic/setup.bash
fi
if [[ -f "${NAV_WS}/devel/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${NAV_WS}/devel/setup.bash"
fi

unset ROS_HOSTNAME
export ROS_IP=192.168.1.103
export ROS_MASTER_URI=http://192.168.1.103:11311

echo "ROS_MASTER_URI=${ROS_MASTER_URI}"
echo "ROS_IP=${ROS_IP}"
echo "启动建图（关闭 RViz）..."
roslaunch fastlio mapping.launch rviz:=false
