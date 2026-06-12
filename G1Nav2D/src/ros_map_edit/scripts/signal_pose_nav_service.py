#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import math
import os
import subprocess
import threading

import actionlib
import rospy
import tf
import tf.transformations as tf_trans
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import Int32, String

from ros_map_edit.srv import SignalPoseNav, SignalPoseNavResponse
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient


class PendingSignalCommand:
    def __init__(self, signal, need_reply):
        self.signal = int(signal)
        self.event = threading.Event() if need_reply else None
        self.success = False
        self.message = ""


class SignalPoseNavService:
    def __init__(self):
        rospy.init_node("signal_pose_nav_service", anonymous=False)

        map_file = rospy.get_param("~map_file", "/home/unitree/Unitree_G1_Navigation/hri.yaml")
        self.poses_json_file = rospy.get_param("~poses_json_file", map_file.replace(".yaml", "_point.json"))
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.navigation_timeout = rospy.Duration(rospy.get_param("~navigation_timeout", 180.0))
        self.goal_xy_tolerance = rospy.get_param("~goal_xy_tolerance", 0.45)
        self.goal_yaw_tolerance = rospy.get_param("~goal_yaw_tolerance", 0.55)
        self.patrol_xy_tolerance = rospy.get_param("~patrol_xy_tolerance", 0.5)
        self.status_check_hz = rospy.get_param("~status_check_hz", 5.0)
        self.service_name = rospy.get_param("~service_name", "/signal_pose_nav_service")
        self.signal_topic = rospy.get_param("~signal_topic", "/signal_pose_nav")
        self.patrol_enabled = bool(rospy.get_param("~patrol_enabled_on_start", False))
        self.announce_topic = rospy.get_param("~announce_topic", "/navigation_announce")
        self.audio_enabled = bool(rospy.get_param("~audio_enabled", True))
        self.audio_network_interface = rospy.get_param("~audio_network_interface", "eth1")
        self.audio_speaker_id = int(rospy.get_param("~audio_speaker_id", 0))
        self.audio_volume = int(rospy.get_param("~audio_volume", 85))
        self.speak_command_template = rospy.get_param("~speak_command_template", "")

        self.patrol_pose_ids = [0, 6]
        if len(self.patrol_pose_ids) != 2:
            raise RuntimeError("patrol_pose_ids 需要恰好两个点位")
        self.next_patrol_index = 0

        self.signal_sequences = {
            0: [8],
            1: [1, 5],
        }
        self.signal_enable_patrol = 2
        self.signal_disable_patrol = 3

        self.poses_by_id = {}
        self.tf_listener = tf.TransformListener()
        self._command_lock = threading.Lock()
        self._pending_commands = []
        self.announce_pub = rospy.Publisher(self.announce_topic, String, queue_size=10)
        self.audio_client = None

        self.move_base_client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("等待 move_base action server...")
        if not self.move_base_client.wait_for_server(rospy.Duration(10.0)):
            raise RuntimeError("无法连接到 move_base action server")

        self.init_audio_client()

        self.load_poses()

        self.service = rospy.Service(self.service_name, SignalPoseNav, self.handle_service)
        self.signal_sub = rospy.Subscriber(self.signal_topic, Int32, self.handle_signal_topic, queue_size=10)
        self.worker_thread = threading.Thread(target=self.worker_loop, name="signal_patrol_worker", daemon=True)
        self.worker_thread.start()

        rospy.loginfo("巡航 + 信号导航服务已启动")
        rospy.loginfo("  service: %s", self.service_name)
        rospy.loginfo("  topic:   %s (std_msgs/Int32)", self.signal_topic)
        rospy.loginfo("  pose json: %s", self.poses_json_file)
        rospy.loginfo(
            "  success tolerance: xy<=%.2fm yaw<=%.2frad",
            self.goal_xy_tolerance,
            self.goal_yaw_tolerance,
        )
        rospy.loginfo("  patrol tolerance: xy<=%.2fm (忽略朝向)", self.patrol_xy_tolerance)
        rospy.loginfo("  patrol: %s (往返)", self.patrol_pose_ids)
        rospy.loginfo("  patrol_on_start: %s", self.patrol_enabled)
        rospy.loginfo("  audio_enabled: %s, audio_if: %s", self.audio_enabled, self.audio_network_interface)
        rospy.loginfo("  signal=0 -> 播报开始识人 -> 8(0.5m,0.55rad) -> 停5s -> 0(0.5m,忽略朝向) -> 播报开始巡航")
        rospy.loginfo("  signal=1 -> 播报开始接物 -> 1(0.3m,0.55rad) -> 5(0.5m,0.55rad) -> 停5s播报物品已送达 -> 6(0.5m,忽略朝向) -> 播报开始巡航")
        rospy.loginfo("  signal=2 -> 开启巡航，signal=3 -> 关闭巡航")

    @staticmethod
    def normalize_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def init_audio_client(self):
        if not self.audio_enabled:
            rospy.loginfo("语音播报已禁用")
            return
        try:
            ChannelFactoryInitialize(0, self.audio_network_interface)
            client = AudioClient()
            client.SetTimeout(10.0)
            client.Init()
            if self.audio_volume >= 0:
                set_code = client.SetVolume(self.audio_volume)
                if set_code != 0:
                    rospy.logwarn("设置音量失败，code=%s", set_code)
            self.audio_client = client
            rospy.loginfo("语音播报初始化成功")
        except Exception as exc:
            self.audio_client = None
            rospy.logwarn("语音播报初始化失败，将仅发布文本播报: %s", str(exc))

    def announce(self, text):
        rospy.loginfo("[播报] %s", text)
        try:
            self.announce_pub.publish(String(data=text))
        except Exception as exc:
            rospy.logwarn("发布播报话题失败: %s", str(exc))

        if self.audio_client is not None:
            try:
                code = self.audio_client.TtsMaker(text, self.audio_speaker_id)
                if code != 0:
                    rospy.logwarn("TTS 播报失败，code=%s text=%s", code, text)
            except Exception as exc:
                rospy.logwarn("TTS 播报异常: %s", str(exc))
            return

        if self.speak_command_template:
            try:
                cmd = self.speak_command_template.format(text=text)
                subprocess.Popen(["bash", "-lc", cmd], start_new_session=True)
            except Exception as exc:
                rospy.logwarn("执行播报命令失败: %s", str(exc))

    def enqueue_command(self, command):
        with self._command_lock:
            self._pending_commands.append(command)

    def has_pending_command(self):
        with self._command_lock:
            return len(self._pending_commands) > 0

    def pop_next_command(self):
        with self._command_lock:
            if not self._pending_commands:
                return None
            return self._pending_commands.pop(0)

    def goal_error(self, pose_data):
        try:
            trans, rot = self.tf_listener.lookupTransform(self.frame_id, self.base_frame, rospy.Time(0))
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as exc:
            rospy.logwarn_throttle(2.0, "无法获取 TF %s -> %s: %s", self.frame_id, self.base_frame, str(exc))
            return None

        dx = float(pose_data["x"]) - trans[0]
        dy = float(pose_data["y"]) - trans[1]
        distance = (dx * dx + dy * dy) ** 0.5
        goal_yaw = float(pose_data["theta"])
        robot_yaw = tf_trans.euler_from_quaternion(rot)[2]
        yaw_error = abs(self.normalize_angle(goal_yaw - robot_yaw))
        return distance, yaw_error

    def reached_by_tolerance(self, pose_data, xy_tolerance, yaw_tolerance):
        error = self.goal_error(pose_data)
        if error is None:
            return False, None
        distance, yaw_error = error
        if yaw_tolerance is None:
            reached = distance <= xy_tolerance
        else:
            reached = distance <= xy_tolerance and yaw_error <= yaw_tolerance
        return reached, (distance, yaw_error)

    def load_poses(self):
        self.poses_by_id = {}
        if not os.path.exists(self.poses_json_file):
            rospy.logwarn("位姿文件不存在: %s", self.poses_json_file)
            return

        try:
            with open(self.poses_json_file, "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception as exc:
            rospy.logerr("读取位姿文件失败: %s", str(exc))
            return

        for index, point in enumerate(data.get("points", [])):
            if point is None:
                continue
            if not all(k in point for k in ("x", "y", "theta")):
                rospy.logwarn("槽位 %d 缺少 x/y/theta，已跳过: %s", index, point)
                continue
            try:
                point_id = int(point.get("id", index))
            except (TypeError, ValueError):
                rospy.logwarn("槽位 %d 的 id 非法，已跳过: %s", index, point)
                continue
            self.poses_by_id[point_id] = point

        rospy.loginfo("加载位姿成功: %d 个", len(self.poses_by_id))

    def create_goal(self, pose_data):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame_id
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = float(pose_data["x"])
        goal.target_pose.pose.position.y = float(pose_data["y"])
        goal.target_pose.pose.position.z = 0.0
        qx, qy, qz, qw = tf_trans.quaternion_from_euler(0.0, 0.0, float(pose_data["theta"]))
        goal.target_pose.pose.orientation.x = qx
        goal.target_pose.pose.orientation.y = qy
        goal.target_pose.pose.orientation.z = qz
        goal.target_pose.pose.orientation.w = qw
        return goal

    def navigate_to_pose_id(self, pose_id, allow_interrupt, xy_tolerance, yaw_tolerance):
        pose_data = self.poses_by_id.get(pose_id)
        if pose_data is None:
            return False, "位姿 ID={} 不存在，请先保存该位姿".format(pose_id), "failed"

        rospy.loginfo(
            "导航到 ID=%d: x=%.3f y=%.3f theta=%.3f (xy<=%.2f, yaw<=%s)",
            pose_id,
            float(pose_data["x"]),
            float(pose_data["y"]),
            float(pose_data["theta"]),
            xy_tolerance,
            "忽略" if yaw_tolerance is None else f"{yaw_tolerance:.2f}",
        )

        self.move_base_client.send_goal(self.create_goal(pose_data))
        start_time = rospy.Time.now()
        rate = rospy.Rate(self.status_check_hz)

        while not rospy.is_shutdown():
            if allow_interrupt and self.has_pending_command():
                self.move_base_client.cancel_goal()
                return False, "巡航目标被信号打断", "interrupted"

            reached, error = self.reached_by_tolerance(pose_data, xy_tolerance, yaw_tolerance)
            if reached:
                self.move_base_client.cancel_goal()
                distance, yaw_error = error
                return (
                    True,
                    "导航到 ID={} 到达阈值内(distance={:.3f}, yaw={:.3f})".format(
                        pose_id, distance, yaw_error
                    ),
                    "success",
                )

            state = self.move_base_client.get_state()
            if state == GoalStatus.SUCCEEDED:
                return True, "导航到 ID={} 成功".format(pose_id), "success"

            if state in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
                if allow_interrupt and self.has_pending_command():
                    return False, "巡航目标被抢占用于信号任务", "interrupted"
                return False, "导航到 ID={} 被取消(状态={})".format(pose_id, state), "failed"

            if state in (GoalStatus.REJECTED, GoalStatus.ABORTED, GoalStatus.LOST):
                return False, "导航到 ID={} 失败，move_base 状态={}".format(pose_id, state), "failed"

            if rospy.Time.now() - start_time > self.navigation_timeout:
                self.move_base_client.cancel_goal()
                return False, "导航到 ID={} 超时".format(pose_id), "failed"

            rate.sleep()

        self.move_base_client.cancel_goal()
        return False, "ROS 关闭，中断导航", "failed"

    def set_resume_patrol_after(self, pose_id):
        if pose_id == self.patrol_pose_ids[0]:
            self.next_patrol_index = 1
        elif pose_id == self.patrol_pose_ids[1]:
            self.next_patrol_index = 0

    def execute_signal(self, signal):
        if signal == self.signal_enable_patrol:
            self.patrol_enabled = True
            self.announce("开始巡航")
            return True, "已开启巡航模式"

        if signal == self.signal_disable_patrol:
            self.patrol_enabled = False
            self.move_base_client.cancel_goal()
            return True, "已关闭巡航模式"

        if signal not in self.signal_sequences:
            return False, "不支持的信号: {}，仅支持 0/1/2/3".format(signal)

        self.load_poses()
        if signal == 0:
            self.announce("开始识人")
            ok, msg, _ = self.navigate_to_pose_id(8, allow_interrupt=False, xy_tolerance=0.5, yaw_tolerance=0.55)
            if not ok:
                return False, "信号 0 执行失败: {}".format(msg)
            rospy.loginfo("信号 0: 在点位 8 停留 5.0 秒")
            rospy.sleep(5.0)
            ok, msg, _ = self.navigate_to_pose_id(0, allow_interrupt=False, xy_tolerance=0.5, yaw_tolerance=None)
            if not ok:
                return False, "信号 0 执行失败: {}".format(msg)
            self.patrol_enabled = True
            self.set_resume_patrol_after(0)
            self.announce("开始巡航")
            return True, "信号 0 执行完成，恢复巡航"

        self.announce("开始接物")
        ok, msg, _ = self.navigate_to_pose_id(1, allow_interrupt=False, xy_tolerance=0.3, yaw_tolerance=0.55)
        if not ok:
            return False, "信号 1 执行失败: {}".format(msg)
        ok, msg, _ = self.navigate_to_pose_id(5, allow_interrupt=False, xy_tolerance=0.5, yaw_tolerance=0.55)
        if not ok:
            return False, "信号 1 执行失败: {}".format(msg)
        rospy.loginfo("信号 1: 在点位 5 停留 5.0 秒")
        rospy.sleep(5.0)
        self.announce("物品已送达")
        ok, msg, _ = self.navigate_to_pose_id(6, allow_interrupt=False, xy_tolerance=0.5, yaw_tolerance=None)
        if not ok:
            return False, "信号 1 执行失败: {}".format(msg)
        self.patrol_enabled = True
        self.set_resume_patrol_after(6)
        self.announce("开始巡航")
        return True, "信号 1 执行完成，恢复巡航"

    def worker_loop(self):
        rospy.loginfo("开始后台巡航线程")
        while not rospy.is_shutdown():
            command = self.pop_next_command()
            if command is not None:
                success, message = self.execute_signal(command.signal)
                if success:
                    rospy.loginfo("[signal %d] %s", command.signal, message)
                else:
                    rospy.logwarn("[signal %d] %s", command.signal, message)
                if command.event is not None:
                    command.success = success
                    command.message = message
                    command.event.set()
                continue

            if not self.patrol_enabled:
                rospy.sleep(0.1)
                continue

            self.load_poses()
            patrol_pose = self.patrol_pose_ids[self.next_patrol_index]
            ok, msg, status = self.navigate_to_pose_id(
                patrol_pose,
                allow_interrupt=True,
                xy_tolerance=self.patrol_xy_tolerance,
                yaw_tolerance=None,
            )
            if status == "interrupted":
                continue

            if ok:
                rospy.loginfo("巡航点 %d 完成", patrol_pose)
                self.next_patrol_index = (self.next_patrol_index + 1) % len(self.patrol_pose_ids)
            else:
                rospy.logwarn("巡航点 %d 失败: %s", patrol_pose, msg)
                rospy.sleep(0.5)

    def handle_service(self, req):
        signal = int(req.signal)
        supported = set(self.signal_sequences.keys()) | {
            self.signal_enable_patrol,
            self.signal_disable_patrol,
        }
        if signal not in supported:
            return SignalPoseNavResponse(
                success=False,
                message="不支持的信号: {}，仅支持 0/1/2/3".format(signal),
            )

        command = PendingSignalCommand(signal=signal, need_reply=True)
        self.enqueue_command(command)
        while not rospy.is_shutdown():
            if command.event.wait(0.2):
                return SignalPoseNavResponse(success=command.success, message=command.message)

        return SignalPoseNavResponse(success=False, message="ROS 已关闭，未完成信号任务")

    def handle_signal_topic(self, msg):
        signal = int(msg.data)
        supported = set(self.signal_sequences.keys()) | {
            self.signal_enable_patrol,
            self.signal_disable_patrol,
        }
        if signal not in supported:
            rospy.logwarn("忽略不支持的信号: %d", signal)
            return
        self.enqueue_command(PendingSignalCommand(signal=signal, need_reply=False))
        rospy.loginfo("收到信号 %d，已加入执行队列", signal)


if __name__ == "__main__":
    try:
        SignalPoseNavService()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except RuntimeError as exc:
        rospy.logerr(str(exc))
