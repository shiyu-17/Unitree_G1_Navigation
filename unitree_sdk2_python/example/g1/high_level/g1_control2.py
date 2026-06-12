#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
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

        # G1 导航速度安全层：限幅、禁用侧移、低通平滑。
        self.stop_threshold = rospy.get_param("~stop_threshold", 0.02)
        self.max_forward_speed = rospy.get_param("~max_forward_speed", 0.3)
        self.max_backward_speed = rospy.get_param("~max_backward_speed", 0.1)
        self.max_angular_speed = rospy.get_param("~max_angular_speed", 0.3)
        self.filter_alpha = rospy.get_param("~filter_alpha", 0.3)
        self.last_vx = 0.0
        self.last_wz = 0.0

        # 订阅 /cmd_vel
        rospy.Subscriber("/cmd_vel", Twist, self.cmd_vel_callback)
        rospy.loginfo("Subscribed to /cmd_vel")

    @staticmethod
    def _clamp(value, limit):
        return max(-limit, min(limit, value))

    def _filter(self, target, last):
        return self.filter_alpha * target + (1.0 - self.filter_alpha) * last

    def _limit_and_smooth(self, vx, wz):
        vx = max(-self.max_backward_speed, min(self.max_forward_speed, vx))
        wz = self._clamp(wz, self.max_angular_speed)

        vx = self._filter(vx, self.last_vx)
        wz = self._filter(wz, self.last_wz)

        if abs(vx) < self.stop_threshold:
            vx = 0.0
        if abs(wz) < self.stop_threshold:
            wz = 0.0

        self.last_vx = vx
        self.last_wz = wz
        return vx, wz

    def _stop(self):
        self.last_vx = 0.0
        self.last_wz = 0.0
        self._send_move(0.0, 0.0, 0.0)

    def cmd_vel_callback(self, msg: Twist):
        vx = msg.linear.x      # 前后移动
        wz = msg.angular.z     # 旋转

        # G1 侧移稳定性较差，导航链路强制禁用 vy。
        if abs(vx) < self.stop_threshold and abs(wz) < self.stop_threshold:
            rospy.logwarn_throttle(1.0, "Velocity and angular velocity too small. Robot stop.")
            self._stop()
            return

        vx_out, wz_out = self._limit_and_smooth(vx, wz)
        rospy.loginfo_throttle(
            1.0,
            f"Move: in=({vx:+.2f},{msg.linear.y:+.2f},{wz:+.2f}) -> out=({vx_out:+.2f},+0.00,{wz_out:+.2f})",
        )
        self._send_move(vx_out, 0.0, wz_out)

    def _send_move(self, vx, vy, wz):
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
