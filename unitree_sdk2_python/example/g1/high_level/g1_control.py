#!/usr/bin/env python3
import math
import rospy
import tf
from actionlib_msgs.msg import GoalID
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
import sys

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

class CmdVelController:
    def __init__(self, network_interface):
        # 初始化 Unitree SDK
        rospy.loginfo("Initializing Unitree LocoClient...")
        ChannelFactoryInitialize(0, network_interface)

        self.sport_client = LocoClient()
        self.sport_client.SetTimeout(10.0)
        self.sport_client.Init()

        self.can_move = False  # 标志位：是否可以开始运动
        self.goal_pose = None
        self.goal_cancelled = False
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.goal_stop_xy_tolerance = rospy.get_param("~goal_stop_xy_tolerance", 0.25)
        self.goal_stop_yaw_tolerance = rospy.get_param("~goal_stop_yaw_tolerance", 0.55)
        self.tf_listener = tf.TransformListener()
        self.cancel_pub = rospy.Publisher("/move_base/cancel", GoalID, queue_size=1)

        # 订阅 /cmd_vel
        rospy.Subscriber("/cmd_vel", Twist, self.cmd_vel_callback)
        rospy.loginfo("Subscribed to /cmd_vel")

        # 订阅全局路径
        rospy.Subscriber("/move_base/GlobalPlanner/plan", Path, self.path_callback)
        rospy.loginfo("Subscribed to global path topic /move_base/GlobalPlanner/plan")
        rospy.Subscriber("/move_base/current_goal", PoseStamped, self.goal_callback)
        rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.goal_callback)
        rospy.loginfo("Subscribed to move_base goal topics")

    @staticmethod
    def _normalize_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _yaw_from_quaternion(q):
        return tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

    def goal_callback(self, msg: PoseStamped):
        self.goal_pose = msg
        self.goal_cancelled = False
        self.can_move = True

    def _send_stop(self):
        try:
            self.sport_client.Move(0.0, 0.0, 0.0)
        except Exception as e:
            rospy.logerr(f"Failed to send stop command: {e}")

    def _cancel_move_base_goal(self):
        cancel_msg = GoalID()
        cancel_msg.stamp = rospy.Time(0)
        cancel_msg.id = ""
        self.cancel_pub.publish(cancel_msg)
        self.goal_cancelled = True
        self.can_move = False
        self.goal_pose = None
        rospy.logwarn("Goal reached. Cancel move_base goal to stop further cmd_vel.")

    def _goal_reached_by_threshold(self):
        if self.goal_pose is None:
            return False

        goal_frame = self.goal_pose.header.frame_id or "map"
        try:
            trans, rot = self.tf_listener.lookupTransform(goal_frame, self.base_frame, rospy.Time(0))
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(2.0, f"Goal stop check skipped, TF unavailable: {e}")
            return False

        goal = self.goal_pose.pose
        dx = goal.position.x - trans[0]
        dy = goal.position.y - trans[1]
        distance = math.hypot(dx, dy)
        goal_yaw = self._yaw_from_quaternion(goal.orientation)
        robot_yaw = tf.transformations.euler_from_quaternion(rot)[2]
        yaw_error = abs(self._normalize_angle(goal_yaw - robot_yaw))

        if distance <= self.goal_stop_xy_tolerance and yaw_error <= self.goal_stop_yaw_tolerance:
            rospy.logwarn_throttle(
                1.0,
                "Goal threshold reached. Stop robot. distance=%.2f yaw_error=%.2f",
                distance,
                yaw_error,
            )
            return True

        return False

    def path_callback(self, msg: Path):
        if len(msg.poses) > 0:
            if self.goal_cancelled:
                self.can_move = False
                return
            if not self.can_move:
                rospy.loginfo("Global path received, robot can start moving.")
            self.can_move = True
        else:
            if self.can_move:
                rospy.logwarn("Global path is empty, robot cannot move.")
            self.can_move = False

    def cmd_vel_callback(self, msg: Twist):
        vx = msg.linear.x      # 前后移动
        vy = msg.linear.y      # 横向移动
        wz = msg.angular.z     # 旋转

        if self._goal_reached_by_threshold():
            self._send_stop()
            if not self.goal_cancelled:
                self._cancel_move_base_goal()
            return

        # 如果 cmd_vel 全 0，则认为不能移动
        if vx == 0.0 and vy == 0.0 and wz == 0.0:
            if self.can_move:
                rospy.logwarn("Received cmd_vel is all zeros. Robot will stop.")
            self._send_stop()
            return
        # 如果 cmd_vel 速度太小，则认为不能移动
        if vx <= 0.05 and vy <=0.05 and wz == 0.05:
            if self.can_move:
                rospy.logwarn("Received cmd_vel is all zeros. Robot will stop.")
            self.can_move = False
            return

        # 如果之前因为路径为空而不能动，也忽略
        if not self.can_move:
            rospy.logwarn("Global path not received or empty. Ignoring cmd_vel.")
            return

        rospy.loginfo(f"Received cmd_vel: vx={vx:.2f}, vy={vy:.2f}, wz={wz:.2f}")
        try:
            self.sport_client.Move(vx, vy, wz)
        except Exception as e:
            rospy.logerr(f"Failed to send Move command: {e}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(f"Usage: rosrun your_package cmd_vel_control.py networkInterface")
        sys.exit(-1)

    network_interface = sys.argv[1]

    rospy.init_node("unitree_cmd_vel_controller", anonymous=False)
    rospy.logwarn("Make sure the robot is in a safe environment before sending cmd_vel commands!")

    controller = CmdVelController(network_interface)

    rospy.spin()