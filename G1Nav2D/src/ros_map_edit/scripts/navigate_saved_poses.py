#!/usr/bin/env python
# -*- coding: utf-8 -*-

import json
import math
import os
import sys

import actionlib
import rospy
import tf
import tf.transformations as tf_trans
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal


class SavedPoseNavigator:
    def __init__(self):
        rospy.init_node('saved_pose_navigator', anonymous=True)

        map_file = rospy.get_param('~map_file', '/home/unitree/Unitree_G1_Navigation/hri.yaml')
        self.poses_json_file = rospy.get_param('~poses_json_file', map_file.replace('.yaml', '_point.json'))
        self.frame_id = rospy.get_param('~frame_id', 'map')
        self.base_frame = rospy.get_param('~base_frame', 'base_link')
        self.goal_xy_tolerance = rospy.get_param('~goal_xy_tolerance', 0.25)
        self.goal_yaw_tolerance = rospy.get_param('~goal_yaw_tolerance', 0.55)
        self.navigation_timeout = rospy.Duration(rospy.get_param('~navigation_timeout', 300.0))
        self.cancel_settle_time = rospy.get_param('~cancel_settle_time', 0.5)
        self.rate_hz = rospy.get_param('~rate_hz', 5.0)
        self.wait_enter_between_goals = rospy.get_param('~wait_enter_between_goals', True)

        self.tf_listener = tf.TransformListener()
        self.move_base_client = actionlib.SimpleActionClient('move_base', MoveBaseAction)

        rospy.loginfo("等待 move_base action server...")
        if not self.move_base_client.wait_for_server(rospy.Duration(10.0)):
            raise RuntimeError("无法连接到 move_base action server")

        rospy.loginfo("已连接 move_base，位姿文件: %s", self.poses_json_file)

    @staticmethod
    def normalize_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def load_pose_sequence(self):
        if not os.path.exists(self.poses_json_file):
            rospy.logerr("位姿文件不存在: %s", self.poses_json_file)
            return []

        try:
            with open(self.poses_json_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except Exception as e:
            rospy.logerr("读取位姿文件失败: %s", str(e))
            return []

        sequence = []
        for index, pose in enumerate(data.get('points', [])):
            if pose is None:
                continue

            if not all(key in pose for key in ('x', 'y', 'theta')):
                rospy.logwarn("跳过缺少 x/y/theta 的槽位 %d: %s", index, pose)
                continue

            sequence.append((index, pose))

        rospy.loginfo("加载到 %d 个有效导航点", len(sequence))
        return sequence

    def create_goal(self, pose_data):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame_id
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = pose_data['x']
        goal.target_pose.pose.position.y = pose_data['y']
        goal.target_pose.pose.position.z = 0.0

        qx, qy, qz, qw = tf_trans.quaternion_from_euler(0.0, 0.0, pose_data['theta'])
        goal.target_pose.pose.orientation.x = qx
        goal.target_pose.pose.orientation.y = qy
        goal.target_pose.pose.orientation.z = qz
        goal.target_pose.pose.orientation.w = qw
        return goal

    def lookup_robot_pose(self):
        try:
            trans, rot = self.tf_listener.lookupTransform(self.frame_id, self.base_frame, rospy.Time(0))
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(
                2.0,
                "无法获取 TF %s -> %s: %s",
                self.frame_id,
                self.base_frame,
                str(e),
            )
            return None

        yaw = tf_trans.euler_from_quaternion(rot)[2]
        return trans[0], trans[1], yaw

    def goal_reached(self, pose_data):
        robot_pose = self.lookup_robot_pose()
        if robot_pose is None:
            return False

        robot_x, robot_y, robot_yaw = robot_pose
        dx = pose_data['x'] - robot_x
        dy = pose_data['y'] - robot_y
        distance = math.hypot(dx, dy)
        yaw_error = abs(self.normalize_angle(pose_data['theta'] - robot_yaw))
        return distance <= self.goal_xy_tolerance and yaw_error <= self.goal_yaw_tolerance

    def cancel_current_goal(self):
        self.move_base_client.cancel_goal()
        self.move_base_client.wait_for_result(rospy.Duration(2.0))
        rospy.sleep(self.cancel_settle_time)

    def navigate_to_pose(self, slot_index, pose_data):
        rospy.loginfo(
            "导航到槽位 %d: x=%.3f y=%.3f theta=%.3f",
            slot_index,
            pose_data['x'],
            pose_data['y'],
            pose_data['theta'],
        )

        self.move_base_client.send_goal(self.create_goal(pose_data))
        start_time = rospy.Time.now()
        rate = rospy.Rate(self.rate_hz)

        while not rospy.is_shutdown():
            if self.goal_reached(pose_data):
                rospy.logwarn("槽位 %d 已到达阈值，取消当前 move_base 目标", slot_index)
                self.cancel_current_goal()
                return True

            state = self.move_base_client.get_state()
            if state == GoalStatus.SUCCEEDED:
                rospy.loginfo("槽位 %d 导航成功", slot_index)
                return True

            if state in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
                if self.goal_reached(pose_data):
                    rospy.loginfo("槽位 %d 已被取消且机器人在目标阈值内，按成功处理", slot_index)
                    return True
                rospy.logwarn("槽位 %d 目标被取消，但尚未到达阈值", slot_index)
                return False

            if state in (GoalStatus.REJECTED, GoalStatus.ABORTED, GoalStatus.LOST):
                rospy.logwarn("槽位 %d 导航失败，move_base 状态: %d", slot_index, state)
                return False

            if rospy.Time.now() - start_time > self.navigation_timeout:
                rospy.logwarn("槽位 %d 导航超时，取消当前目标", slot_index)
                self.cancel_current_goal()
                return False

            rate.sleep()

        self.cancel_current_goal()
        return False

    def run(self):
        pose_sequence = self.load_pose_sequence()
        if not pose_sequence:
            rospy.logwarn("没有可导航的保存位姿")
            return

        success_count = 0
        for slot_index, pose_data in pose_sequence:
            if rospy.is_shutdown():
                break

            if self.navigate_to_pose(slot_index, pose_data):
                success_count += 1
            else:
                rospy.logwarn("停止顺序导航，失败槽位: %d", slot_index)
                break

            if self.wait_enter_between_goals and success_count < len(pose_sequence):
                self.wait_for_enter()

        rospy.loginfo("顺序导航结束，成功 %d/%d", success_count, len(pose_sequence))

    def wait_for_enter(self):
        if not sys.stdin.isatty():
            rospy.logwarn("当前不是交互式终端，无法等待回车，将继续下一个目标")
            return

        try:
            input("已到达当前目标点，按回车开始下一个目标...")
        except EOFError:
            rospy.logwarn("未能读取回车输入，将继续下一个目标")


if __name__ == '__main__':
    try:
        SavedPoseNavigator().run()
    except rospy.ROSInterruptException:
        pass
    except RuntimeError as e:
        rospy.logerr(str(e))
