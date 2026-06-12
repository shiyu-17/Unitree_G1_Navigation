source /opt/ros/noetic/setup.bash
unset ROS_HOSTNAME
export ROS_IP=192.168.1.103
export ROS_MASTER_URI=http://192.168.1.103:11311
roslaunch fastlio mapping.launch