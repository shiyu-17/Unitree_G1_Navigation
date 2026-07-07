#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import math
import os
import threading
import urllib.error
import urllib.request
from collections import deque
from datetime import datetime
from typing import Deque, Dict, Optional, Tuple

import actionlib
import rospy
import tf
import tf.transformations as tf_trans
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import Int32, String

try:
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
except Exception:  # pragma: no cover
    ChannelFactoryInitialize = None
    AudioClient = None


class PullTaskOrchestrator:
    """
    独立任务编排节点（单文件）：
      - 信号 2: 开始在 0-2 两点巡航（播报）
      - 信号 3: 暂停巡航（播报）
      - 信号 4: 暂停导航（播报，可在任务过程中触发）
      - 信号 5: 继续导航（播报）
      - 信号 0: 开始找人 -> 到 0 -> 正在寻找徐静 -> 停 5s -> 已找到徐静 -> 继续巡航
      - 信号 1: 开始找咖啡 -> 到 1 -> 正在取咖啡 -> 正在送货 -> 到 3 -> 咖啡来了 -> 到 2 -> 任务完成，继续巡航

    在关键阶段会向远端服务器上报状态（report_stage）：
      - signal 1 / stage arrived_before_grab : 导航到达抓取物体前
      - signal 2 / stage grabbed_start_nav   : 抓取物体后准备开始导航
      - signal 3 / stage task_end            : 任务结束
            task_type fetch_object -> 接物任务整体结束
            task_type wait_person  -> 待人任务结束
    """

    def __init__(self):
        rospy.init_node("pull_task_orchestrator", anonymous=False)

        self.poses_json_file = rospy.get_param(
            "~poses_json_file",
            "/home/unitree/Unitree_G1_Navigation/hri_point.json",
        )
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.signal_topic = rospy.get_param("~signal_topic", "/signal_pose_nav")
        self.announce_topic = rospy.get_param("~announce_topic", "/navigation_announce")

        self.navigation_timeout = rospy.Duration(float(rospy.get_param("~navigation_timeout", 180.0)))
        self.status_check_hz = float(rospy.get_param("~status_check_hz", 5.0))
        self.patrol_xy_tolerance = float(rospy.get_param("~patrol_xy_tolerance", 0.5))

        self.task0_xy_tolerance = float(rospy.get_param("~task0_xy_tolerance", 0.5))
        self.task1_stage1_xy_tolerance = float(rospy.get_param("~task1_stage1_xy_tolerance", 0.3))
        self.task1_stage1_yaw_tolerance = float(rospy.get_param("~task1_stage1_yaw_tolerance", 0.55))
        self.task1_stage2_xy_tolerance = float(rospy.get_param("~task1_stage2_xy_tolerance", 0.5))
        self.task1_stage2_yaw_tolerance = float(rospy.get_param("~task1_stage2_yaw_tolerance", 0.55))
        self.task1_stage3_xy_tolerance = float(rospy.get_param("~task1_stage3_xy_tolerance", 0.5))

        patrol_ids = rospy.get_param("~patrol_ids", [0, 2])
        if not isinstance(patrol_ids, list) or len(patrol_ids) != 2:
            raise RuntimeError("参数 patrol_ids 必须是长度为 2 的列表，例如 [0, 2]")
        self.patrol_ids = [int(patrol_ids[0]), int(patrol_ids[1])]
        self.next_patrol_index = 0
        self.patrol_enabled = bool(rospy.get_param("~patrol_enabled_on_start", False))

        self.audio_enabled = bool(rospy.get_param("~audio_enabled", True))
        self.audio_network_interface = rospy.get_param("~audio_network_interface", "eth1")
        self.audio_speaker_id = int(rospy.get_param("~audio_speaker_id", 0))
        self.audio_volume = int(rospy.get_param("~audio_volume", 100))
        self.audio_volume = max(0, min(100, self.audio_volume))

        # ---- 远端状态上报配置 ----
        self.report_enabled = bool(rospy.get_param("~report_enabled", True))
        self.report_url = rospy.get_param("~report_url", "http://10.113.56.215:8004/")
        self.report_timeout = float(rospy.get_param("~report_timeout", 5.0))

        self.announce_pub = rospy.Publisher(self.announce_topic, String, queue_size=10)
        self.signal_sub = rospy.Subscriber(self.signal_topic, Int32, self.handle_signal, queue_size=20)

        self.audio_client = None
        self.init_audio_client()

        self.tf_listener = tf.TransformListener()
        self.move_base_client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("等待 move_base action server...")
        if not self.move_base_client.wait_for_server(rospy.Duration(15.0)):
            raise RuntimeError("无法连接到 move_base action server")

        self.poses_by_id: Dict[int, dict] = {}
        self.load_poses()

        self._queue: Deque[int] = deque()
        self._queue_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._paused = False
        self._awaiting_signal5 = False
        self._signal5_event = threading.Event()

        self.worker = threading.Thread(target=self.worker_loop, name="pull_task_worker", daemon=True)
        self.worker.start()

        rospy.loginfo("pull_task 节点已启动")
        rospy.loginfo("  signal_topic: %s", self.signal_topic)
        rospy.loginfo("  patrol_ids: %s", self.patrol_ids)
        rospy.loginfo("  patrol_on_start: %s", self.patrol_enabled)
        rospy.loginfo("  poses_json_file: %s", self.poses_json_file)
        rospy.loginfo("  report_enabled: %s, report_url: %s", self.report_enabled, self.report_url)

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def init_audio_client(self):
        if not self.audio_enabled:
            rospy.loginfo("语音播报已禁用")
            return
        if AudioClient is None or ChannelFactoryInitialize is None:
            rospy.logwarn("未找到 unitree 音频 SDK，改为仅发布文本播报")
            return
        try:
            ChannelFactoryInitialize(0, self.audio_network_interface)
            client = AudioClient()
            client.SetTimeout(10.0)
            client.Init()
            code = client.SetVolume(self.audio_volume)
            if code != 0:
                rospy.logwarn("设置音量失败，code=%s", code)
            self.audio_client = client
            rospy.loginfo("语音播报初始化成功，音量=%d", self.audio_volume)
        except Exception as exc:
            self.audio_client = None
            rospy.logwarn("语音播报初始化失败，将仅发布文本播报: %s", str(exc))

    def announce(self, text: str):
        rospy.loginfo("[播报] %s", text)
        try:
            self.announce_pub.publish(String(data=text))
        except Exception as exc:
            rospy.logwarn("发布播报话题失败: %s", str(exc))

        if self.audio_client is not None:
            try:
                code = self.audio_client.TtsMaker(text, self.audio_speaker_id)
                if code != 0:
                    rospy.logwarn("TTS 播报失败，code=%s, text=%s", code, text)
            except Exception as exc:
                rospy.logwarn("TTS 播报异常: %s", str(exc))

    # ---------- 远端状态上报 ----------

    def report_stage(self, signal: int, stage: str, task_type: str):
        """向远端服务器上报任务阶段状态。

        失败只记日志、不打断任务；发送放到后台线程，绝不阻塞导航主流程。
        """
        if not self.report_enabled:
            rospy.loginfo("状态上报已禁用，跳过: signal=%s stage=%s task_type=%s",
                          signal, stage, task_type)
            return

        payload = {
            "signal": int(signal),
            "stage": stage,
            "task_type": task_type,
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "node": "pull_task_orchestrator",
        }
        threading.Thread(
            target=self._do_report,
            args=(payload,),
            name="pull_task_report",
            daemon=True,
        ).start()

    def _do_report(self, payload: dict):
        try:
            data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            req = urllib.request.Request(
                self.report_url,
                data=data,
                headers={
                    "Content-Type": "application/json",
                    "User-Agent": "G1PullTaskReporter/1.0",
                },
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=self.report_timeout) as resp:
                code = resp.getcode()
                body = resp.read().decode("utf-8", "ignore").strip()
            rospy.loginfo("状态上报成功(HTTP %s): %s; resp=%s", code, payload, body[:200])
        except urllib.error.HTTPError as exc:
            rospy.logwarn("状态上报失败(HTTP %s，不影响任务): %s; payload=%s",
                          exc.code, exc.reason, payload)
        except Exception as exc:
            rospy.logwarn("状态上报失败(不影响任务): %s; payload=%s", str(exc), payload)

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
                rospy.logwarn("槽位 %d 缺少 x/y/theta，已跳过", index)
                continue
            try:
                point_id = int(point.get("id", index))
                self.poses_by_id[point_id] = point
            except (TypeError, ValueError):
                rospy.logwarn("槽位 %d id 非法，已跳过", index)
        rospy.loginfo("加载位姿成功: %d 个", len(self.poses_by_id))

    def create_goal(self, pose_data: dict) -> MoveBaseGoal:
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

    def goal_error(self, pose_data: dict) -> Optional[Tuple[float, float]]:
        try:
            trans, rot = self.tf_listener.lookupTransform(self.frame_id, self.base_frame, rospy.Time(0))
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            return None

        dx = float(pose_data["x"]) - trans[0]
        dy = float(pose_data["y"]) - trans[1]
        dist = math.hypot(dx, dy)
        goal_yaw = float(pose_data["theta"])
        robot_yaw = tf_trans.euler_from_quaternion(rot)[2]
        yaw_err = abs(self.normalize_angle(goal_yaw - robot_yaw))
        return dist, yaw_err

    def reached_by_tolerance(
        self,
        pose_data: dict,
        xy_tolerance: float,
        yaw_tolerance: Optional[float],
    ) -> Tuple[bool, Optional[Tuple[float, float]]]:
        err = self.goal_error(pose_data)
        if err is None:
            return False, None
        dist, yaw_err = err
        if yaw_tolerance is None:
            return dist <= xy_tolerance, (dist, yaw_err)
        return dist <= xy_tolerance and yaw_err <= yaw_tolerance, (dist, yaw_err)

    def is_paused(self) -> bool:
        with self._state_lock:
            return self._paused

    def set_paused(self, paused: bool):
        changed = False
        with self._state_lock:
            if self._paused != paused:
                self._paused = paused
                changed = True
        if not changed:
            return
        if paused:
            self.move_base_client.cancel_goal()
            self.announce("暂停导航")
        else:
            self.announce("继续导航")

    def enqueue_task(self, signal: int):
        with self._queue_lock:
            self._queue.append(int(signal))

    def has_pending_task(self) -> bool:
        with self._queue_lock:
            return len(self._queue) > 0

    def pop_task(self) -> Optional[int]:
        with self._queue_lock:
            if not self._queue:
                return None
            return self._queue.popleft()

    def handle_signal(self, msg: Int32):
        signal = int(msg.data)
        if signal in (0, 1, 2, 3):
            self.enqueue_task(signal)
            rospy.loginfo("收到任务信号 %d，已入队", signal)
            return
        if signal == 4:
            self.set_paused(True)
            return
        if signal == 5:
            self.set_paused(False)
            with self._state_lock:
                if self._awaiting_signal5:
                    self._signal5_event.set()
            return
        rospy.logwarn("忽略不支持的信号: %d（支持 0/1/2/3/4/5）", signal)

    def wait_until_resume(self) -> bool:
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if not self.is_paused():
                return True
            rate.sleep()
        return False

    def sleep_with_pause(self, sec: float) -> bool:
        end = rospy.Time.now() + rospy.Duration(sec)
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if rospy.Time.now() >= end:
                return True
            if self.is_paused():
                if not self.wait_until_resume():
                    return False
            rate.sleep()
        return False

    def wait_for_signal5(self) -> bool:
        """在点位等待继续信号(5)，用于信号1流程的分段执行。"""
        self._signal5_event.clear()
        with self._state_lock:
            self._awaiting_signal5 = True

        try:
            rate = rospy.Rate(10)
            while not rospy.is_shutdown():
                if self._signal5_event.is_set():
                    return True
                rate.sleep()
            return False
        finally:
            with self._state_lock:
                self._awaiting_signal5 = False

    def navigate_to_pose_id(
        self,
        pose_id: int,
        xy_tolerance: float,
        yaw_tolerance: Optional[float],
        allow_task_interrupt: bool,
    ) -> Tuple[bool, str, str]:
        self.load_poses()
        pose_data = self.poses_by_id.get(pose_id)
        if pose_data is None:
            return False, f"位姿 ID={pose_id} 不存在，请先保存该点位", "failed"

        rospy.loginfo(
            "导航到 ID=%d (xy<=%.2f, yaw<=%s)",
            pose_id,
            xy_tolerance,
            "忽略" if yaw_tolerance is None else f"{yaw_tolerance:.2f}",
        )

        goal = self.create_goal(pose_data)
        self.move_base_client.send_goal(goal)
        start = rospy.Time.now()
        rate = rospy.Rate(max(1.0, self.status_check_hz))

        while not rospy.is_shutdown():
            if self.is_paused():
                self.move_base_client.cancel_goal()
                if not self.wait_until_resume():
                    return False, "ROS 已关闭", "failed"
                self.move_base_client.send_goal(goal)
                start = rospy.Time.now()
                continue

            if allow_task_interrupt and self.has_pending_task():
                self.move_base_client.cancel_goal()
                return False, f"导航到 ID={pose_id} 被新任务打断", "interrupted"

            reached, err = self.reached_by_tolerance(pose_data, xy_tolerance, yaw_tolerance)
            if reached:
                self.move_base_client.cancel_goal()
                dist, yaw_err = err if err is not None else (0.0, 0.0)
                return True, f"ID={pose_id} 到达阈值内(dist={dist:.3f}, yaw={yaw_err:.3f})", "success"

            state = self.move_base_client.get_state()
            if state == GoalStatus.SUCCEEDED:
                return True, f"ID={pose_id} 到达成功", "success"
            if state in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
                if self.is_paused():
                    rate.sleep()
                    continue
                if allow_task_interrupt and self.has_pending_task():
                    return False, f"ID={pose_id} 被打断", "interrupted"
                return False, f"ID={pose_id} 被取消(state={state})", "failed"
            if state in (GoalStatus.REJECTED, GoalStatus.ABORTED, GoalStatus.LOST):
                return False, f"ID={pose_id} 失败(state={state})", "failed"

            if rospy.Time.now() - start > self.navigation_timeout:
                self.move_base_client.cancel_goal()
                return False, f"ID={pose_id} 超时", "failed"

            rate.sleep()

        self.move_base_client.cancel_goal()
        return False, "ROS 已关闭", "failed"

    def set_resume_patrol_after(self, pose_id: int):
        if pose_id == self.patrol_ids[0]:
            self.next_patrol_index = 1
        elif pose_id == self.patrol_ids[1]:
            self.next_patrol_index = 0

    def execute_signal_0(self) -> Tuple[bool, str]:
        self.announce("开始找人")
        ok, msg, _ = self.navigate_to_pose_id(
            pose_id=0,
            xy_tolerance=self.task0_xy_tolerance,
            yaw_tolerance=None,
            allow_task_interrupt=False,
        )
        if not ok:
            return False, f"信号 0 失败: {msg}"

        self.announce("正在寻找徐静")
        if not self.sleep_with_pause(5.0):
            return False, "信号 0 在等待阶段被中断"
        self.announce("已找到徐静")

        self.patrol_enabled = True
        self.set_resume_patrol_after(0)
        self.announce("任务完成，继续巡航")
        # 上报③：待人任务结束（找到徐静、交互结束、转入巡航）
        self.report_stage(signal=3, stage="task_end", task_type="wait_person")
        return True, "信号 0 完成"

    def execute_signal_1(self) -> Tuple[bool, str]:
        self.announce("开始找咖啡")
        ok, msg, _ = self.navigate_to_pose_id(
            pose_id=1,
            xy_tolerance=self.task1_stage1_xy_tolerance,
            yaw_tolerance=self.task1_stage1_yaw_tolerance,
            allow_task_interrupt=False,
        )
        if not ok:
            return False, f"信号 1 失败(到 1): {msg}"

        # 到达点位后明确取消当前目标，避免残留目标导致状态不一致
        self.move_base_client.cancel_goal()
        # 上报①：导航到达抓取物体前（已到达 1 号点，尚未取物）
        self.report_stage(signal=1, stage="arrived_before_grab", task_type="fetch_object")
        self.announce("正在取咖啡")
        self.announce("已到达1号点位，等待信号5继续导航")
        if not self.wait_for_signal5():
            return False, "信号 1 失败: 等待信号5时 ROS 已关闭"

        # 上报②：抓取物体后准备开始导航（收到信号5，取物完成、准备送货）
        self.report_stage(signal=2, stage="grabbed_start_nav", task_type="fetch_object")
        self.announce("收到信号5，继续导航")
        self.announce("正在送货，前往3号点位")
        ok, msg, _ = self.navigate_to_pose_id(
            pose_id=3,
            xy_tolerance=self.task1_stage2_xy_tolerance,
            yaw_tolerance=self.task1_stage2_yaw_tolerance,
            allow_task_interrupt=False,
        )
        if not ok:
            return False, f"信号 1 失败(到 3): {msg}"

        self.announce("咖啡来了")
        ok, msg, _ = self.navigate_to_pose_id(
            pose_id=2,
            xy_tolerance=self.task1_stage3_xy_tolerance,
            yaw_tolerance=None,
            allow_task_interrupt=False,
        )
        if not ok:
            return False, f"信号 1 失败(到 2): {msg}"

        self.patrol_enabled = True
        self.set_resume_patrol_after(2)
        self.announce("任务完成，继续巡航")
        # 上报③：接物任务整体结束（送达后回去巡航）
        self.report_stage(signal=3, stage="task_end", task_type="fetch_object")
        return True, "信号 1 完成"

    def execute_task_signal(self, signal: int) -> Tuple[bool, str]:
        if signal == 2:
            self.patrol_enabled = True
            self.announce("开始在 0 - 2 两点间巡航")
            return True, "巡航已开启"

        if signal == 3:
            self.patrol_enabled = False
            self.move_base_client.cancel_goal()
            self.announce("暂停巡航")
            return True, "巡航已暂停"

        if signal == 0:
            return self.execute_signal_0()

        if signal == 1:
            return self.execute_signal_1()

        return False, f"不支持的任务信号: {signal}"

    def worker_loop(self):
        rospy.loginfo("后台任务线程已启动")
        while not rospy.is_shutdown():
            signal = self.pop_task()
            if signal is not None:
                ok, message = self.execute_task_signal(signal)
                if ok:
                    rospy.loginfo("[signal %d] %s", signal, message)
                else:
                    rospy.logwarn("[signal %d] %s", signal, message)
                continue

            if not self.patrol_enabled:
                rospy.sleep(0.1)
                continue

            patrol_pose_id = self.patrol_ids[self.next_patrol_index]
            ok, msg, status = self.navigate_to_pose_id(
                pose_id=patrol_pose_id,
                xy_tolerance=self.patrol_xy_tolerance,
                yaw_tolerance=None,
                allow_task_interrupt=True,
            )
            if status == "interrupted":
                continue
            if ok:
                self.next_patrol_index = (self.next_patrol_index + 1) % len(self.patrol_ids)
            else:
                rospy.logwarn("巡航到 ID=%d 失败: %s", patrol_pose_id, msg)
                rospy.sleep(0.3)


if __name__ == "__main__":
    try:
        PullTaskOrchestrator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except RuntimeError as exc:
        rospy.logerr(str(exc))
