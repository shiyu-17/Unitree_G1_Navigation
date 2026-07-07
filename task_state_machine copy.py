2
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
室内养老机器人任务状态机。

按 business_logic.md 实现：
  - 终端指令为任务入口：2=巡航 / 1=接物 / 0=待人 / 5=摇操作结束 / q=放弃等待寻人
  - 订阅 /signal_4 作为寻人成功信号
  - 直接使用 move_base action 下发/取消导航目标
  - 使用 Unitree G1 AudioClient 播报，失败时退化为 ROS 文本话题
"""

import atexit
import hashlib
import json
import math
import os
import queue
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Optional, Tuple

import actionlib
import rosgraph
import rospy
import tf
import tf.transformations as tf_trans
import uvicorn
from actionlib_msgs.msg import GoalStatus
from fastapi import FastAPI, Header, HTTPException
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from pydantic import BaseModel
from std_msgs.msg import Empty, String
from std_srvs.srv import Empty as EmptySrv

try:
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
except Exception:  # pragma: no cover - 允许在无 Unitree SDK 环境下做语法检查
    ChannelFactoryInitialize = None
    AudioClient = None


@dataclass
class NavResult:
    ok: bool
    status: str
    message: str


class TaskStateMachine:
    STATE_CRUISE = "S1"
    STATE_FETCH_TO_SHELF = "S2"
    STATE_SHAKE_OPERATION = "S3"
    STATE_DELIVERING = "S4"
    STATE_DELIVERY_COMPLETE = "S4_DONE"
    STATE_WAIT_PERSON_TO_POINT = "S5"
    STATE_WAIT_PERSON_RESULT = "S6"
    STATE_RETURN_CRUISE = "S1p"

    def __init__(self):
        rospy.init_node("task_state_machine", anonymous=False)

        self.poses_json_file = rospy.get_param(
            "~poses_json_file",
            "/home/unitree/Unitree_G1_Navigation/hri_point.json",
        )
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.navigation_timeout = rospy.Duration(float(rospy.get_param("~navigation_timeout", 180.0)))
        self.status_check_hz = float(rospy.get_param("~status_check_hz", 5.0))

        self.cruise_pose_id = int(rospy.get_param("~cruise_pose_id", 2))
        self.fetch_pose_id = int(rospy.get_param("~fetch_pose_id", 1))
        self.person_pose_id = int(rospy.get_param("~person_pose_id", 4))
        self.deliver_pose_id = int(rospy.get_param("~deliver_pose_id", 3))
        self.person_complete_return_pose_id = int(rospy.get_param("~person_complete_return_pose_id", 0))

        self.default_xy_tolerance = float(rospy.get_param("~default_xy_tolerance", 0.35))
        self.default_yaw_tolerance = float(rospy.get_param("~default_yaw_tolerance", 0.55))
        self.fetch_xy_tolerance = float(rospy.get_param("~fetch_xy_tolerance", 0.35))
        self.person_xy_tolerance = float(rospy.get_param("~person_xy_tolerance", 0.35))
        self.person_yaw_tolerance = float(rospy.get_param("~person_yaw_tolerance", 0.55))
        self.cruise_xy_tolerance = float(rospy.get_param("~cruise_xy_tolerance", 0.35))
        self.delivery_complete_pause_sec = float(rospy.get_param("~delivery_complete_pause_sec", 10.0))

        self.announce_topic = rospy.get_param("~announce_topic", "/tts_text")
        self.signal4_topic = rospy.get_param("~signal4_topic", "/signal_4")
        self.grasp_complete_topic = rospy.get_param("~grasp_complete_topic", "/signal_5")
        self.delivery_continue_topic = rospy.get_param("~delivery_continue_topic", "/signal_6")
        self.audio_enabled = bool(rospy.get_param("~audio_enabled", True))
        self.audio_network_interface = rospy.get_param("~audio_network_interface", "eth1")
        self.audio_speaker_id = int(rospy.get_param("~audio_speaker_id", 0))
        self.audio_volume = max(0, min(100, int(rospy.get_param("~audio_volume", 100))))
        self.navigation_check_period = float(rospy.get_param("~navigation_check_period", 2.0))
        self.navigation_script_hint = rospy.get_param(
            "~navigation_script_hint",
            "cd /home/unitree/Unitree_G1_Navigation && bash ./navigation.sh",
        )
        self.navigation_process_pattern = rospy.get_param(
            "~navigation_process_pattern",
            "navigation.sh|run_robot_navigation.sh",
        )
        self.clear_local_on_nav_success = bool(rospy.get_param("~clear_local_on_nav_success", True))
        self.clear_local_before_nav_start = bool(rospy.get_param("~clear_local_before_nav_start", True))
        self.clear_local_costmap_service = rospy.get_param(
            "~clear_local_costmap_service", "/move_base/local_costmap/clear"
        )
        self.clear_costmaps_service = rospy.get_param(
            "~clear_costmaps_service", "/move_base/clear_costmaps"
        )

        # 集成 A4 receiver 配置
        self.receiver_enabled = bool(rospy.get_param("~receiver_enabled", True))
        self.receiver_host = rospy.get_param("~receiver_host", "0.0.0.0")
        self.receiver_port = int(rospy.get_param("~receiver_port", 8000))
        default_upload_dir = Path(__file__).resolve().parent / "uploads"
        self.receiver_upload_dir = Path(rospy.get_param(
            "~receiver_upload_dir",
            str(default_upload_dir),
        ))
        self.receiver_upload_dir.mkdir(parents=True, exist_ok=True)
        self.receiver_api_key = rospy.get_param("~receiver_api_key", "my-secret-key")

        # 集成 A1 poll_task 配置
        self.a1_poller_enabled = bool(rospy.get_param("~a1_poller_enabled", True))
        self.a1_task_url = rospy.get_param(
            "~a1_task_url",
            "http://219.223.204.104:18080/a2/submit.json",
        )
        self.a1_poll_interval = float(rospy.get_param("~a1_poll_interval", 10.0))
        self.a1_http_timeout = float(rospy.get_param("~a1_http_timeout", 8.0))

        default_a1_dir = Path(__file__).resolve().parent / "a1"
        self.a1_task_dir = Path(rospy.get_param("~a1_task_dir", str(default_a1_dir)))
        self.a1_task_dir.mkdir(parents=True, exist_ok=True)

        self.a1_marker_file = self.a1_task_dir / ".last_task.json"
        self.a1_service_name = rospy.get_param("~a1_service_name", "/signal_pose_nav_service")

        self.a1_task_signal_map = {
            "wait_person": 0,
            "fetch_object": 1,
        }

        self.reach_signal_enabled = bool(rospy.get_param("~reach_signal_enabled", True))
        self.reach_signal_server = rospy.get_param("~reach_signal_server", "http://192.168.1.118:8004")
        self.reach_signal_api_path = rospy.get_param("~reach_signal_api_path", "/api/text")
        self.reach_signal_api_key = rospy.get_param("~reach_signal_api_key", self.receiver_api_key)
        self.reach_signal_timeout = float(rospy.get_param("~reach_signal_timeout", 5.0))
        reach_signal_pose_ids = rospy.get_param("~reach_signal_pose_ids", [3, 4])
        if isinstance(reach_signal_pose_ids, str):
            reach_signal_pose_ids = [pose_id.strip() for pose_id in reach_signal_pose_ids.split(",")]
        self.reach_signal_pose_ids = {
            int(pose_id) for pose_id in reach_signal_pose_ids if str(pose_id).strip()
        }

        self.state = self.STATE_CRUISE
        self.active_goal_id: Optional[int] = None
        self._task_accept_block_until_pose_id: Optional[int] = None
        self._task_accept_block_reason = ""
        self._current_a1_task_file = ""
        self._cleanup_done = False
        self.poses_by_id: Dict[int, dict] = {}
        self._lock = threading.RLock()
        self._commands: "queue.Queue[str]" = queue.Queue()
        self._person_found_event = threading.Event()
        self._grasp_complete_event = threading.Event()
        self._delivery_continue_event = threading.Event()
        self._shutdown_event = threading.Event()
        rospy.on_shutdown(self.cleanup_all_tasks_on_exit)
        atexit.register(self.cleanup_all_tasks_on_exit)

        self.announce_pub = rospy.Publisher(self.announce_topic, String, queue_size=10)
        self.signal4_sub = rospy.Subscriber(self.signal4_topic, Empty, self.handle_signal4, queue_size=5)
        self.grasp_complete_sub = rospy.Subscriber(self.grasp_complete_topic, Empty, self.handle_grasp_complete, queue_size=5)
        self.delivery_continue_sub = rospy.Subscriber(
            self.delivery_continue_topic,
            Empty,
            self.handle_delivery_continue,
            queue_size=5,
        )
        self.tf_listener = tf.TransformListener()

        # 注册 /signal_pose_nav_service 服务，接收 A1 轮询的信号
        from std_srvs.srv import SetBool, SetBoolResponse
        self.signal_service = rospy.Service(
            "/signal_pose_nav_service",
            SetBool,
            self.handle_signal_service,
        )
        rospy.loginfo("已注册服务: /signal_pose_nav_service")

        self.audio_client = None
        self.init_audio_client()

        self.move_base_client = self.wait_for_navigation_ready()

        self.load_poses()

        self.start_receiver_server()

        self.start_a1_poller()

        self.worker_thread = threading.Thread(target=self.worker_loop, name="task_state_worker", daemon=True)
        self.input_thread = threading.Thread(target=self.terminal_input_loop, name="terminal_input", daemon=True)
        self.worker_thread.start()
        self.input_thread.start()

        self.show_boot_message()

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def init_audio_client(self):
        if not self.audio_enabled:
            rospy.loginfo("语音播报已禁用")
            return
        if AudioClient is None or ChannelFactoryInitialize is None:
            rospy.logwarn("未找到 Unitree 音频 SDK，将只发布文本播报")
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
            rospy.logwarn("语音播报初始化失败，将只发布文本播报: %s", exc)

    def start_receiver_server(self):
        """启动 A4 receiver FastAPI 服务"""
        if not self.receiver_enabled:
            rospy.loginfo("A4 receiver 已禁用")
            return

        app = FastAPI()
        machine = self

        class TextPayload(BaseModel):
            text: str
            source: Optional[str] = None
            meta: Optional[Dict] = None

        def check_auth(x_api_key: Optional[str]):
            if x_api_key != machine.receiver_api_key:
                raise HTTPException(status_code=401, detail="Invalid API key")

        @app.post("/api/text")
        async def receive_text(
            payload: TextPayload,
            x_api_key: Optional[str] = Header(default=None)
        ):
            check_auth(x_api_key)

            text_id = str(uuid.uuid4())
            save_path = machine.receiver_upload_dir / f"{text_id}.json"

            save_path.write_text(
                json.dumps(payload.dict(), ensure_ascii=False, indent=2),
                encoding="utf-8"
            )

            rospy.loginfo("收到 A4 文本结果: text=%s, saved_to=%s", payload.text, save_path)

            return {
                "status": "ok",
                "type": "text",
                "id": text_id,
                "saved_to": str(save_path)
            }

        def run_server():
            try:
                uvicorn.run(
                    app,
                    host=self.receiver_host,
                    port=self.receiver_port,
                    log_level="warning"
                )
            except Exception as exc:
                rospy.logwarn("A4 receiver 服务启动失败: %s", exc)

        self.receiver_thread = threading.Thread(
            target=run_server,
            name="a4_receiver_server",
            daemon=True
        )
        self.receiver_thread.start()
        rospy.loginfo("A4 receiver 已启动: http://%s:%d/api/text", self.receiver_host, self.receiver_port)

    def read_latest_a4_text(self, log_missing: bool = True) -> Optional[str]:
        """读取 uploads 目录下最新的 json 文件，返回 text 字段值，并立即删除该文件。"""
        latest_file: Optional[Path] = None
        try:
            json_files = [path for path in self.receiver_upload_dir.glob("*.json") if path.is_file()]
            if not json_files:
                if log_missing:
                    print("尚未收到 A4 的 json 结果。", flush=True)
                return None

            latest_file = max(json_files, key=lambda p: p.stat().st_mtime)

            with latest_file.open("r", encoding="utf-8") as f:
                data = json.load(f)

            text = str(data.get("text", "")).strip()

            rospy.loginfo("读取 A4 最新结果: file=%s text=%s", latest_file, text)
            print(f"读取 A4 结果成功: {latest_file.name}", flush=True)
            return text

        except Exception as exc:
            print(f"读取 A4 最新结果失败：{exc}", flush=True)
            rospy.logwarn("读取 A4 最新结果失败: %s", exc)
            return None
        finally:
            if latest_file is not None:
                try:
                    latest_file.unlink()
                    rospy.loginfo("已删除 A4 json 文件: %s", latest_file)
                except FileNotFoundError:
                    pass
                except Exception as exc:
                    rospy.logwarn("删除 A4 json 文件失败: %s", exc)

    def announce_a4_person_result(self, a4_text: str) -> bool:
        if a4_text == "1":
            self.announce("找到静姐啦")
            return True
        self.announce("暂时没有找到静姐")
        return False

    # ---------------- A1 task poller (集成自 poll_task.py) ----------------

    def start_a1_poller(self):
        """启动 A1 任务轮询线程"""
        if not self.a1_poller_enabled:
            rospy.loginfo("A1 poller 已禁用")
            return

        self.a1_poller_thread = threading.Thread(
            target=self.a1_poller_loop,
            name="a1_task_poller",
            daemon=True,
        )
        self.a1_poller_thread.start()
        rospy.loginfo(
            "A1 poller 已启动: url=%s interval=%.1fs dir=%s",
            self.a1_task_url, self.a1_poll_interval, self.a1_task_dir,
        )

    def fetch_a1_remote_task(self):
        """从 A1 远端接口拉取任务 JSON。成功返回 (data, raw)，失败返回 (None, None)。"""
        req = urllib.request.Request(
            self.a1_task_url,
            headers={
                "Accept": "application/json",
                "User-Agent": "G1NavA1Poller/1.0",
                "Cache-Control": "no-cache",
            },
        )

        try:
            with urllib.request.urlopen(req, timeout=self.a1_http_timeout) as resp:
                status = resp.getcode()
                raw = resp.read()

            if status != 200:
                rospy.logwarn("A1 HTTP 状态非 200: %s", status)
                return None, None

        except urllib.error.HTTPError as exc:
            rospy.logwarn("A1 HTTP 错误: %s %s", exc.code, exc.reason)
            return None, None
        except urllib.error.URLError as exc:
            rospy.logwarn_throttle(10.0, "A1 网络错误: %s", exc.reason)
            return None, None
        except Exception as exc:
            rospy.logwarn_throttle(10.0, "A1 拉取远端任务异常: %s", exc)
            return None, None

        try:
            data = json.loads(raw.decode("utf-8"))
        except Exception as exc:
            rospy.logwarn("A1 JSON 解析失败: %s; raw=%r", exc, raw[:200])
            return None, None

        if not isinstance(data, dict):
            rospy.logwarn("A1 返回内容不是 JSON 对象: type=%s", type(data).__name__)
            return None, None

        return data, raw

    def a1_content_hash(self, raw: bytes) -> str:
        return hashlib.sha256(raw).hexdigest()

    def load_a1_last_marker(self) -> dict:
        try:
            with self.a1_marker_file.open("r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return {}

    def save_a1_last_marker(self, marker: dict):
        try:
            tmp = self.a1_marker_file.with_suffix(".tmp")
            with tmp.open("w", encoding="utf-8") as f:
                json.dump(marker, f, ensure_ascii=False, indent=2)
            os.replace(str(tmp), str(self.a1_marker_file))
        except Exception as exc:
            rospy.logwarn("保存 A1 任务标记失败: %s", exc)

    def is_new_a1_task(self, data: dict, raw: bytes, last_marker: dict) -> bool:
        task_id = data.get("task_id")
        cur_hash = self.a1_content_hash(raw)

        if task_id:
            return str(task_id) != str(last_marker.get("task_id"))

        return cur_hash != last_marker.get("content_hash")

    def save_a1_task_file(self, raw: bytes, task_id: str) -> Path:
        ts = time.strftime("%Y%m%d_%H%M%S")
        safe_id = "".join(
            c if c.isalnum() or c in "-_" else "_"
            for c in str(task_id)
        )[:64]

        save_path = self.a1_task_dir / f"a1_task_{ts}_{safe_id}.json"

        with save_path.open("wb") as f:
            f.write(raw)

        rospy.loginfo("A1 任务已保存到本地: %s", save_path)
        return save_path

    def call_a1_signal_service(
        self,
        signal_value: int,
        task_id: str = "service",
        local_file: Optional[Path] = None,
    ) -> bool:
        """空闲时将 A1 信号转换为当前任务；忙碌时直接拒收，不排队。"""
        signal_value = int(signal_value)

        # 映射 A1 信号到终端命令
        if signal_value == 0:
            cmd = "0"
            task_name = "wait_person"
        elif signal_value == 1:
            cmd = "1"
            task_name = "fetch_object"
        else:
            rospy.logwarn("A1 未知信号值: %s，已忽略", signal_value)
            return False

        block_message = self.task_intake_block_message()
        if block_message is not None:
            rospy.logwarn("A1 任务未接收: task_id=%s signal=%s reason=%s", task_id, signal_value, block_message)
            print(f"A1 新任务未接收：task_id={task_id}。{block_message}", flush=True)
            return False

        self._commands.put(cmd)
        rospy.loginfo("A1 任务已接收: task_id=%s signal=%s -> %s -> cmd=%s", task_id, signal_value, task_name, cmd)
        print(f"A1 任务已接收：task_id={task_id}，{task_name}。", flush=True)

        return True

    def process_a1_task(self, data: dict, raw: bytes) -> bool:
        """读取 task_type，空闲时立即接收；忙碌时拒收，不建立任务队列。"""
        task_id = str(data.get("task_id", "unknown"))

        try:
            task_type = data.get("task_type")
            rospy.loginfo("A1 任务类型: task_id=%s task_type=%s", task_id, task_type)

            if task_type not in self.a1_task_signal_map:
                rospy.logwarn("A1 未知 task_type='%s'，跳过服务调用。", task_type)
                return False

            signal_value = self.a1_task_signal_map[task_type]
            return self.call_a1_signal_service(signal_value, task_id=task_id)

        except Exception as exc:
            rospy.logwarn("A1 处理任务异常: %s", exc)
            return False

    def delete_a1_task_file(self, local_file: str):
        if not local_file:
            return
        try:
            path = Path(local_file)
            path.unlink()
            rospy.loginfo("已删除执行完成的 A1 本地任务文件: %s", path)
        except FileNotFoundError:
            pass
        except Exception as exc:
            rospy.logwarn("删除执行完成的 A1 本地任务文件失败: %s", exc)

    def cleanup_all_tasks_on_exit(self):
        with self._lock:
            if self._cleanup_done:
                return
            self._cleanup_done = True
            self._shutdown_event.set()
            self._task_accept_block_until_pose_id = None
            self._task_accept_block_reason = ""
            current_a1_task_file = self._current_a1_task_file
            self._current_a1_task_file = ""

        pending_a1_files = []
        with self._commands.mutex:
            self._commands.queue.clear()

        if current_a1_task_file:
            pending_a1_files.append(current_a1_task_file)
        pending_a1_files.extend(str(path) for path in self.a1_task_dir.glob("a1_task_*.json"))

        removed_files = 0
        for local_file in sorted(set(filter(None, pending_a1_files))):
            try:
                Path(local_file).unlink()
                removed_files += 1
            except FileNotFoundError:
                pass
            except Exception as exc:
                rospy.logwarn("退出清理 A1 任务文件失败: %s (%s)", local_file, exc)

        try:
            if getattr(self, "move_base_client", None) is not None:
                self.move_base_client.cancel_all_goals()
                self.set_active_goal(None)
        except Exception as exc:
            rospy.logwarn("退出清理导航目标失败: %s", exc)

        rospy.loginfo("退出清理完成：已清空所有当前任务，删除 A1 本地任务文件 %d 个", removed_files)
        print(f"退出清理完成：已清空所有当前任务，删除 A1 本地任务文件 {removed_files} 个。", flush=True)

    def a1_poller_loop(self):
        """A1 任务轮询主循环（独立线程，持续轮询）"""
        rospy.loginfo("A1 poller_loop 已启动。")
        last_marker = self.load_a1_last_marker()
        if last_marker:
            rospy.loginfo(
                "A1 加载历史标记: task_id=%s ts=%s",
                last_marker.get("task_id"),
                last_marker.get("ts"),
            )

        # 空闲等待任务时，如果目标位置持续没有 JSON，则按固定间隔播报提示。
        next_no_data_announce_time = time.time() + float(rospy.get_param("~a1_no_data_interval", 10.0))
        a1_announce_text = rospy.get_param("~a1_announce_text", "等待任务")
        a1_no_data_interval = float(rospy.get_param("~a1_no_data_interval", 10.0))

        while not rospy.is_shutdown():
            try:
                block_message = self.task_intake_block_message()
                if block_message is not None:
                    rospy.logwarn_throttle(5.0, "A1 轮询暂停接收新任务: %s", block_message)
                    time.sleep(self.a1_poll_interval)
                    continue

                data, raw = self.fetch_a1_remote_task()
                if data is not None and raw is not None:
                    # 成功拉取到有效 JSON
                    next_no_data_announce_time = time.time() + a1_no_data_interval

                    if self.is_new_a1_task(data, raw, last_marker):
                        task_type = data.get("task_type")
                        rospy.loginfo(
                            "A1 检测到新任务: task_id=%s task_type=%s",
                            data.get("task_id"), task_type,
                        )
                        block_message = self.task_intake_block_message()
                        if block_message is not None:
                            rospy.logwarn_throttle(5.0, "A1 新任务暂不接收: %s", block_message)
                            print(f"A1 检测到新任务但暂不接收：{block_message}", flush=True)
                            time.sleep(self.a1_poll_interval)
                            continue
                        accepted = self.process_a1_task(data, raw)
                        if accepted:
                            last_marker = {
                                "task_id": data.get("task_id"),
                                "content_hash": self.a1_content_hash(raw),
                                "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
                            }
                            self.save_a1_last_marker(last_marker)
                else:
                    # 未拉到 JSON：空闲等待任务时每隔 10s 播报一次。
                    now = time.time()
                    with self._lock:
                        state = self.state
                    if state == self.STATE_CRUISE and now >= next_no_data_announce_time:
                        rospy.logwarn("A1 目标位置暂无 JSON，空闲等待任务中。")
                        print(f"A1 目标位置暂无 JSON，播报：{a1_announce_text}", flush=True)
                        self.announce(a1_announce_text)
                        next_no_data_announce_time = now + a1_no_data_interval
                    elif state != self.STATE_CRUISE:
                        next_no_data_announce_time = now + a1_no_data_interval
            except Exception as exc:
                rospy.logwarn_throttle(10.0, "A1 轮询循环异常: %s", exc)

            # 短暂休眠避免 CPU 占用过高，同时持续检查 shutdown
            time.sleep(0.5)

    def post_a4_signal(self, text_value: str, event_name: str, pose_id: Optional[int] = None):
        if not self.reach_signal_enabled:
            return

        url = self.reach_signal_server.rstrip("/") + "/" + self.reach_signal_api_path.lstrip("/")
        payload = {
            "text": str(text_value),
            "source": "g1-task-state-machine",
            "event": event_name,
            "meta": {
                "event": event_name,
            },
        }
        if pose_id is not None:
            payload["meta"]["pose_id"] = pose_id

        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        request = urllib.request.Request(
            url,
            data=body,
            headers={
                "Content-Type": "application/json",
                "X-API-Key": self.reach_signal_api_key,
            },
            method="POST",
        )

        try:
            with urllib.request.urlopen(request, timeout=self.reach_signal_timeout) as response:
                response_body = response.read().decode("utf-8", "ignore").strip()
                rospy.loginfo(
                    "已发送 A4 信号: text=%s event=%s pose_id=%s url=%s status=%d body=%s",
                    text_value,
                    event_name,
                    pose_id,
                    url,
                    response.getcode(),
                    response_body,
                )
                print(f"已向 A4 发送信号: text={text_value}, event={event_name}, pose_id={pose_id}", flush=True)
        except urllib.error.HTTPError as exc:
            response_body = exc.read().decode("utf-8", "ignore").strip()
            rospy.logwarn(
                "发送 A4 信号失败: text=%s event=%s pose_id=%s HTTP %s %s",
                text_value,
                event_name,
                pose_id,
                exc.code,
                response_body,
            )
        except urllib.error.URLError as exc:
            rospy.logwarn(
                "发送 A4 信号失败: text=%s event=%s pose_id=%s %s",
                text_value,
                event_name,
                pose_id,
                exc,
            )
        except Exception as exc:
            rospy.logwarn(
                "发送 A4 信号异常: text=%s event=%s pose_id=%s %s",
                text_value,
                event_name,
                pose_id,
                exc,
            )

    def send_reach_signal(self, pose_id: int):
        if pose_id not in self.reach_signal_pose_ids:
            return
        self.post_a4_signal("1", "task-end", pose_id=pose_id)

    def navigation_process_running(self) -> bool:
        try:
            proc = subprocess.run(
                ["pgrep", "-af", self.navigation_process_pattern],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                check=False,
            )
        except FileNotFoundError:
            rospy.logwarn_once("系统缺少 pgrep，跳过 navigation.sh 进程检测")
            return True
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "检测 navigation.sh 进程失败: %s", exc)
            return False

        if proc.returncode != 0:
            return False

        for line in proc.stdout.splitlines():
            if "task_state_machine.py" in line:
                continue
            if "pgrep" in line:
                continue
            return True
        return False

    def wait_for_navigation_ready(self):
        client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        printed_missing_process = False

        while not rospy.is_shutdown():
            nav_process_ok = self.navigation_process_running()
            master_ok = rosgraph.is_master_online()

            if not nav_process_ok and not printed_missing_process:
                printed_missing_process = True
                print(
                    "\n未检测到 navigation.sh / run_robot_navigation.sh 正在运行。\n"
                    f"请先在另一个终端启动导航，例如：\n  {self.navigation_script_hint}\n"
                    "我会继续轮询等待导航打开...\n",
                    flush=True,
                )

            if not master_ok:
                rospy.logwarn_throttle(5.0, "ROS master 未打开，等待导航启动...")
                rospy.sleep(self.navigation_check_period)
                continue

            if client.wait_for_server(rospy.Duration(1.0)):
                if not nav_process_ok:
                    print(
                        "\n未检测到 navigation.sh 进程，但 move_base 已可用，继续启动业务状态机。\n",
                        flush=True,
                    )
                rospy.loginfo("move_base action server 已可用，导航已打开")
                return client

            rospy.logwarn_throttle(5.0, "ROS master 已打开，但 move_base 还不可用，等待导航节点启动...")
            print(
                "\n导航尚未完全打开：ROS master 可用，但 move_base 不可用。\n"
                "请确认 navigation.sh 已启动且导航 launch 没有报错。我会继续轮询...\n",
                flush=True,
            )
            rospy.sleep(self.navigation_check_period)

        raise RuntimeError("ROS 已关闭，未能等到导航启动")

    def announce(self, text: str):
        rospy.loginfo("[播报] %s", text)
        print(f"\n[播报] {text}", flush=True)
        try:
            self.announce_pub.publish(String(data=text))
        except Exception as exc:
            rospy.logwarn("发布文本播报失败: %s", exc)

        if self.audio_client is None:
            return
        try:
            code = self.audio_client.TtsMaker(text, self.audio_speaker_id)
            if code != 0:
                rospy.logwarn("TTS 播报失败，code=%s text=%s", code, text)
        except Exception as exc:
            rospy.logwarn("TTS 播报异常: %s", exc)

    def load_poses(self):
        self.poses_by_id = {}
        if not os.path.exists(self.poses_json_file):
            rospy.logwarn("位姿文件不存在: %s", self.poses_json_file)
            return

        try:
            with open(self.poses_json_file, "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception as exc:
            rospy.logerr("读取位姿文件失败: %s", exc)
            return

        for index, point in enumerate(data.get("points", [])):
            if point is None:
                continue
            if not all(k in point for k in ("x", "y", "theta")):
                rospy.logwarn("槽位 %d 缺少 x/y/theta，已跳过", index)
                continue
            try:
                pose_id = int(point.get("id", index))
            except (TypeError, ValueError):
                rospy.logwarn("槽位 %d 的 id 非法，已跳过", index)
                continue
            self.poses_by_id[pose_id] = point

        rospy.loginfo("加载位姿成功: %d 个", len(self.poses_by_id))

    def show_boot_message(self):
        print(
            "\n导航启动，请先在本地运行 run_localize_rviz.sh 完成重定位。\n"
            "可输入：2=巡航 / 1=接物 / 0=待人\n",
            flush=True,
        )

    def print_prompt(self):
        with self._lock:
            state = self.state

        prompts = {
            self.STATE_CRUISE: "当前 S1：等待任务/巡航待命中。可输入 2=巡航 / 1=接物 / 0=待人",
            self.STATE_FETCH_TO_SHELF: "当前 S2：正在去 1 号接物点，任务完成前不接收新任务，可输入 q 取消",
            self.STATE_SHAKE_OPERATION: "当前 S3：已到达 1 号点位，可以开始摇操作；摇操作结束后输入 5",
            self.STATE_DELIVERING: "当前 S4：正在送物，可输入 q 取消当前任务",
            self.STATE_DELIVERY_COMPLETE: f"当前 S4_DONE：接物任务已完成，输入 6 或发布 {self.delivery_continue_topic} 后返回 ID 0；输入 q 取消返回",
            self.STATE_WAIT_PERSON_TO_POINT: f"当前 S5：正在去 {self.person_pose_id} 号寻人点，任务完成前不接收新任务，可输入 q 取消",
            self.STATE_WAIT_PERSON_RESULT: "当前 S6：已到达寻人点，等待 A4 身份识别结果；终端输入 4 可模拟成功，q 可取消任务",
            self.STATE_RETURN_CRUISE: "当前 S1'：正在自动返回，可输入 q 取消返回",
        }
        print(f"\n{prompts.get(state, '当前状态未知')}\n> ", end="", flush=True)

    def set_state(self, state: str):
        with self._lock:
            self.state = state
        self.print_prompt()

    def set_active_goal(self, pose_id: Optional[int]):
        with self._lock:
            self.active_goal_id = pose_id
        if pose_id is None:
            rospy.loginfo("导航目标已清空")
        else:
            rospy.loginfo("导航目标置为 ID=%d", pose_id)

    def block_new_tasks_until_pose(self, pose_id: int, reason: str):
        with self._lock:
            self._task_accept_block_until_pose_id = int(pose_id)
            self._task_accept_block_reason = reason
        self.drop_pending_task_commands()
        rospy.loginfo("已暂停接收新任务，直到当前任务完成或 q 取消：%s", reason)

    def clear_new_task_block(self, reason: str):
        with self._lock:
            blocked_pose_id = self._task_accept_block_until_pose_id
            if blocked_pose_id is None:
                return
            self._task_accept_block_until_pose_id = None
            self._task_accept_block_reason = ""
        rospy.loginfo("已恢复接收新任务（%s）", reason)

    def new_task_block_message(self) -> Optional[str]:
        with self._lock:
            blocked_pose_id = self._task_accept_block_until_pose_id
            reason = self._task_accept_block_reason
        if blocked_pose_id is None:
            return None
        return f"当前任务执行中，不接收新任务（{reason}）。请等待任务完成，或按 q 终止当前任务。"

    def can_accept_new_task(self) -> bool:
        return self.task_intake_block_message() is None

    def task_intake_block_message(self) -> Optional[str]:
        block_message = self.new_task_block_message()
        if block_message is not None:
            return block_message
        with self._lock:
            state = self.state
            active_goal_id = self.active_goal_id
        if state != self.STATE_CRUISE or active_goal_id is not None:
            return "当前任务执行中，不接收新任务。请等待任务完成，或按 q 终止当前任务。"
        with self._commands.mutex:
            if any(cmd in {"0", "1", "2"} for cmd in self._commands.queue):
                return "已有任务正在启动中，不接收新的任务。"
        return None

    def has_pending_task_command(self) -> bool:
        with self._commands.mutex:
            return any(cmd in {"0", "1", "2"} for cmd in self._commands.queue)

    def drop_pending_task_commands(self):
        with self._commands.mutex:
            kept = [cmd for cmd in self._commands.queue if cmd not in {"0", "1", "2"}]
            self._commands.queue.clear()
            self._commands.queue.extend(kept)

    def pop_queued_command(self, target: str) -> bool:
        with self._commands.mutex:
            commands = list(self._commands.queue)
            for index, cmd in enumerate(commands):
                if cmd == target:
                    del commands[index]
                    self._commands.queue.clear()
                    self._commands.queue.extend(commands)
                    return True
        return False

    def consume_cancel_command(self) -> bool:
        return self.pop_queued_command("q")

    def cancel_task_to_idle(self, reason: str):
        self.clear_new_task_block(reason)
        with self._commands.mutex:
            self._commands.queue.clear()
        try:
            if getattr(self, "move_base_client", None) is not None:
                self.move_base_client.cancel_all_goals()
                self.set_active_goal(None)
        except Exception as exc:
            rospy.logwarn("取消任务时清理导航目标失败: %s", exc)
        print(f"已取消当前任务：{reason}。返回等待任务状态。", flush=True)
        self.set_state(self.STATE_CRUISE)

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
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as exc:
            rospy.logwarn_throttle(2.0, "TF 不可用，暂不能判断到点: %s", exc)
            return None

        dx = float(pose_data["x"]) - trans[0]
        dy = float(pose_data["y"]) - trans[1]
        dist = math.hypot(dx, dy)
        target_yaw = float(pose_data["theta"])
        robot_yaw = tf_trans.euler_from_quaternion(rot)[2]
        yaw_err = abs(self.normalize_angle(target_yaw - robot_yaw))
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
            return dist <= xy_tolerance, err
        return dist <= xy_tolerance and yaw_err <= yaw_tolerance, err

    def has_interrupt_command(self, allowed=("0", "1")) -> bool:
        with self._commands.mutex:
            return any(cmd in allowed for cmd in list(self._commands.queue))

    def cancel_current_goal(self):
        self.move_base_client.cancel_goal()
        settle_deadline = rospy.Time.now() + rospy.Duration(2.0)
        terminal_states = {
            GoalStatus.PREEMPTED,
            GoalStatus.SUCCEEDED,
            GoalStatus.ABORTED,
            GoalStatus.RECALLED,
            GoalStatus.REJECTED,
            GoalStatus.LOST,
        }
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and rospy.Time.now() < settle_deadline:
            if self.move_base_client.get_state() in terminal_states:
                break
            rate.sleep()
        # actionlib 的终态回调可能比 get_state() 稍晚到，留一点结算时间再发新目标。
        rospy.sleep(0.2)

    def try_clear_local_costmap(self, reason: str):
        # 优先清理 local costmap；若当前导航栈不提供该接口，则退化到 clear_costmaps。
        candidates = [self.clear_local_costmap_service, self.clear_costmaps_service]
        for service_name in candidates:
            if not service_name:
                continue
            try:
                rospy.wait_for_service(service_name, timeout=0.3)
            except rospy.ROSException:
                continue
            try:
                rospy.ServiceProxy(service_name, EmptySrv)()
                rospy.loginfo("%s已清图: %s", reason, service_name)
                return
            except Exception as exc:
                rospy.logwarn("调用清图服务失败 (%s): %s", service_name, exc)
        rospy.logwarn_throttle(5.0, "%s清图失败：未找到可用清图服务（local/clear_costmaps）", reason)

    def clear_local_costmap_after_success(self):
        if not self.clear_local_on_nav_success:
            return
        self.try_clear_local_costmap("导航成功后")

    def clear_local_costmap_before_nav_start(self):
        if not self.clear_local_before_nav_start:
            return
        self.try_clear_local_costmap("导航开始前")

    def navigate_to_pose(
        self,
        pose_id: int,
        xy_tolerance: float,
        yaw_tolerance: Optional[float],
        allow_interrupt: bool,
    ) -> NavResult:
        self.load_poses()
        pose_data = self.poses_by_id.get(pose_id)
        if pose_data is None:
            self.set_active_goal(None)
            return NavResult(False, "failed", f"位姿 ID={pose_id} 不存在，请先保存该点位")

        self.clear_local_costmap_before_nav_start()
        goal = self.create_goal(pose_data)
        self.set_active_goal(pose_id)
        rospy.loginfo(
            "导航到 ID=%d (xy<=%.2f, yaw<=%s)",
            pose_id,
            xy_tolerance,
            "忽略" if yaw_tolerance is None else f"{yaw_tolerance:.2f}",
        )
        self.move_base_client.send_goal(goal)

        start = rospy.Time.now()
        rate = rospy.Rate(max(1.0, self.status_check_hz))

        while not rospy.is_shutdown():
            if self.consume_cancel_command():
                self.cancel_current_goal()
                self.set_active_goal(None)
                self.clear_new_task_block("用户按 q 取消导航")
                return NavResult(False, "cancelled", f"ID={pose_id} 被 q 取消")

            if allow_interrupt and self.has_interrupt_command():
                self.cancel_current_goal()
                self.set_active_goal(None)
                return NavResult(False, "interrupted", f"ID={pose_id} 被新指令打断")

            reached, err = self.reached_by_tolerance(pose_data, xy_tolerance, yaw_tolerance)
            if reached:
                self.cancel_current_goal()
                self.set_active_goal(None)
                self.clear_local_costmap_after_success()
                self.send_reach_signal(pose_id)
                dist, yaw_err = err if err else (0.0, 0.0)
                return NavResult(True, "success", f"到达 ID={pose_id}，dist={dist:.3f}, yaw={yaw_err:.3f}")

            state = self.move_base_client.get_state()
            if state == GoalStatus.SUCCEEDED:
                self.set_active_goal(None)
                self.clear_local_costmap_after_success()
                self.send_reach_signal(pose_id)
                return NavResult(True, "success", f"move_base 到达 ID={pose_id}")

            if state in (GoalStatus.REJECTED, GoalStatus.ABORTED, GoalStatus.LOST):
                self.set_active_goal(None)
                return NavResult(False, "failed", f"ID={pose_id} 导航失败，state={state}")

            if state in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
                reached_after_preempt, err_after_preempt = self.reached_by_tolerance(
                    pose_data, xy_tolerance, yaw_tolerance
                )
                if reached_after_preempt:
                    self.set_active_goal(None)
                    self.clear_local_costmap_after_success()
                    self.send_reach_signal(pose_id)
                    dist, yaw_err = err_after_preempt if err_after_preempt else (0.0, 0.0)
                    return NavResult(
                        True,
                        "success",
                        f"ID={pose_id} 被取消/抢占但已在容差内，dist={dist:.3f}, yaw={yaw_err:.3f}",
                    )
                if allow_interrupt and self.has_interrupt_command():
                    self.set_active_goal(None)
                    return NavResult(False, "interrupted", f"ID={pose_id} 被新指令打断，state={state}")
                self.set_active_goal(None)
                return NavResult(False, "failed", f"ID={pose_id} 被外部取消/抢占，state={state}")

            if rospy.Time.now() - start > self.navigation_timeout:
                self.cancel_current_goal()
                self.set_active_goal(None)
                return NavResult(False, "failed", f"ID={pose_id} 导航超时")

            rate.sleep()

        self.cancel_current_goal()
        self.set_active_goal(None)
        return NavResult(False, "failed", "ROS 已关闭")

    def terminal_input_loop(self):
        while not rospy.is_shutdown() and not self._shutdown_event.is_set():
            try:
                self.print_prompt()
                cmd = sys.stdin.readline()
                if cmd == "":
                    rospy.sleep(0.1)
                    continue
                cmd = cmd.strip()
            except Exception:
                continue

            if not cmd:
                continue
            self.handle_terminal_command(cmd)

    def handle_terminal_command(self, cmd: str):
        if cmd not in {"0", "1", "2", "4", "5", "6", "q"}:
            print("无效输入。可用：2=巡航 / 1=接物 / 0=待人 / 5=摇操作结束 / 6=继续巡航 / q=取消当前任务", flush=True)
            return

        with self._lock:
            state = self.state
            active_goal_id = self.active_goal_id

        if cmd == "q":
            if state == self.STATE_CRUISE and active_goal_id is None and not self.has_pending_task_command():
                print("当前没有正在执行的任务，无需取消。", flush=True)
            else:
                print("收到 q：准备取消当前任务。", flush=True)
                self._commands.put(cmd)
            return

        if cmd in {"0", "1", "2"}:
            block_message = self.task_intake_block_message()
            if block_message is not None:
                print(f"{block_message} 已忽略输入 {cmd}。", flush=True)
                return

        if state == self.STATE_DELIVERING:
            print("送物中，指令不可中断，已忽略。", flush=True)
            return

        if cmd == "4":
            if state == self.STATE_WAIT_PERSON_RESULT:
                print("收到终端信号 4：模拟寻人成功。", flush=True)
                self._person_found_event.set()
            else:
                print("信号 4 仅在 S6 等待寻人结果时有效。", flush=True)
            return

        self._commands.put(cmd)

    def handle_signal4(self, _msg: Empty):
        with self._lock:
            state = self.state
        if state != self.STATE_WAIT_PERSON_RESULT:
            rospy.logwarn("收到 /signal_4，但当前不是 S6，已忽略")
            return
        rospy.loginfo("收到 /signal_4：寻人成功")
        self._person_found_event.set()

    def handle_grasp_complete(self, _msg: Empty):
        with self._lock:
            state = self.state
        if state != self.STATE_SHAKE_OPERATION:
            rospy.logwarn("\u6536\u5230 %s\uff0c\u4f46\u5f53\u524d\u4e0d\u662f S3\uff0c\u5df2\u5ffd\u7565", self.grasp_complete_topic)
            return
        rospy.loginfo("\u6536\u5230 %s\uff1a\u6293\u53d6\u5b8c\u6210", self.grasp_complete_topic)
        self._grasp_complete_event.set()

    def handle_delivery_continue(self, _msg: Empty):
        with self._lock:
            state = self.state
        if state != self.STATE_DELIVERY_COMPLETE:
            rospy.logwarn("收到 %s，但当前不是 S4_DONE，已忽略", self.delivery_continue_topic)
            return
        rospy.loginfo("收到 %s：送物完成后开始返回", self.delivery_continue_topic)
        self._delivery_continue_event.set()

    def handle_signal_service(self, req):
        """处理 /signal_pose_nav_service 服务请求，将 A1 信号转换为状态机命令"""
        signal_value = req.data
        rospy.loginfo("收到 /signal_pose_nav_service 请求: signal=%s", signal_value)

        # 映射 A1 信号到终端命令
        if signal_value == 0:
            cmd = "0"
            task_name = "wait_person"
        elif signal_value == 1:
            cmd = "1"
            task_name = "fetch_object"
        else:
            rospy.logwarn("未知信号值: %s，已忽略", signal_value)
            from std_srvs.srv import SetBoolResponse
            return SetBoolResponse(success=False, message="未知信号值")

        queued = self.call_a1_signal_service(int(signal_value), task_id="ros_service")
        if not queued:
            from std_srvs.srv import SetBoolResponse
            return SetBoolResponse(success=False, message=self.task_intake_block_message() or "任务接收失败")

        from std_srvs.srv import SetBoolResponse
        return SetBoolResponse(success=True, message=f"已接收 {task_name} 任务")

    def get_next_command(self, timeout: float = 0.2) -> Optional[str]:
        try:
            return self._commands.get(timeout=timeout)
        except queue.Empty:
            return None

    def drain_invalid_delivery_commands(self):
        # S4 不可中断，进入前清空遗留的 0/1/2/q 指令，避免送物结束后误触发。
        with self._commands.mutex:
            self._commands.queue.clear()

    def run_cruise(self, auto_return: bool, target_pose_id: Optional[int] = None):
        target_pose_id = self.cruise_pose_id if target_pose_id is None else target_pose_id
        self.set_state(self.STATE_RETURN_CRUISE if auto_return else self.STATE_CRUISE)
        self.block_new_tasks_until_pose(
            target_pose_id,
            "自动返回执行中" if auto_return else "巡航任务执行中",
        )
        self.announce("开始巡航" if auto_return else "正在巡航")
        print(f"自动导航返回目标点 ID:{target_pose_id}（可中断）" if auto_return else f"正在导航至巡航点 ID:{target_pose_id}", flush=True)
        result = self.navigate_to_pose(
            target_pose_id,
            xy_tolerance=self.cruise_xy_tolerance,
            yaw_tolerance=self.default_yaw_tolerance,
            allow_interrupt=True,
        )
        if result.status == "cancelled":
            rospy.loginfo(result.message)
            self.cancel_task_to_idle("用户按 q 取消巡航")
            return
        if result.status == "interrupted":
            rospy.loginfo(result.message)
            self.clear_new_task_block("巡航被打断")
            self.set_state(self.STATE_CRUISE)
            return
        if result.ok:
            print("已到达巡航点，等待指令：1=接物 / 0=待人", flush=True)
        else:
            print(f"巡航导航失败：{result.message}。返回等待指令状态。", flush=True)
        self.clear_new_task_block("自动返回完成" if auto_return else "巡航任务完成")
        self.set_state(self.STATE_CRUISE)

    def run_fetch_task(self):
        self.set_state(self.STATE_FETCH_TO_SHELF)
        self.block_new_tasks_until_pose(self.deliver_pose_id, "接物任务执行中")
        self.announce("正在寻找咖啡")
        print(f"正在导航至 ID:{self.fetch_pose_id}", flush=True)
        result = self.navigate_to_pose(
            self.fetch_pose_id,
            xy_tolerance=self.fetch_xy_tolerance,
            yaw_tolerance=self.default_yaw_tolerance,
            allow_interrupt=True,
        )
        if result.status == "cancelled":
            rospy.loginfo(result.message)
            self.cancel_task_to_idle("用户按 q 取消接物任务")
            return
        if result.status == "interrupted":
            rospy.loginfo(result.message)
            self.clear_new_task_block("接物去程被打断")
            return
        if not result.ok:
            print(f"接物去程失败：{result.message}。已清空导航目标，返回巡航等待指令。", flush=True)
            self.clear_new_task_block("接物去程失败")
            self.set_state(self.STATE_CRUISE)
            return

        self.set_state(self.STATE_SHAKE_OPERATION)
        self.post_a4_signal("2", "fetch-start", pose_id=self.fetch_pose_id)
        self._grasp_complete_event.clear()
        self.announce("已到达，可以拿到咖啡")
        print("已到达 1 号点位，可以开始摇操作；摇操作结束后输入 5。", flush=True)

        while not rospy.is_shutdown():
            if self._grasp_complete_event.wait(0.2):
                print(f"收到抓取完成信号 {self.grasp_complete_topic}，开始送物。", flush=True)
                break
            cmd = self.get_next_command(timeout=0.01)
            if cmd is None:
                continue
            if cmd == "q":
                self._grasp_complete_event.clear()
                self.cancel_task_to_idle("用户按 q 取消接物任务")
                return
            if cmd == "5":
                print("收到终端信号 5：模拟抓取完成。", flush=True)
                break
            print("当前已到达接物点，等待抓取完成信号；如需手动兜底请输入 5。", flush=True)

        self._grasp_complete_event.clear()
        self.post_a4_signal("3", "fetch-complete", pose_id=self.fetch_pose_id)
        self.drain_invalid_delivery_commands()
        self.set_state(self.STATE_DELIVERING)
        self.announce("正在运送咖啡")
        print(f"正在送物（不可中断），导航至 ID:{self.deliver_pose_id}", flush=True)
        result = self.navigate_to_pose(
            self.deliver_pose_id,
            xy_tolerance=self.default_xy_tolerance,
            yaw_tolerance=self.default_yaw_tolerance,
            allow_interrupt=False,
        )
        if result.status == "cancelled":
            rospy.loginfo(result.message)
            self.cancel_task_to_idle("用户按 q 取消送物任务")
            return
        if result.ok:
            self.announce("请喝咖啡")
            self.set_state(self.STATE_DELIVERY_COMPLETE)
            self._delivery_continue_event.clear()
            print(f"接物任务完成。等待输入 6 或 {self.delivery_continue_topic} 后返回 ID 0。", flush=True)
            while not rospy.is_shutdown():
                if self._delivery_continue_event.wait(0.2):
                    print(f"收到 {self.delivery_continue_topic}：开始返回 ID 0。", flush=True)
                    break
                cmd = self.get_next_command(timeout=0.01)
                if cmd is None:
                    continue
                if cmd == "q":
                    self._delivery_continue_event.clear()
                    self.cancel_task_to_idle("用户按 q 取消接物任务完成后的返回流程")
                    return
                if cmd == "6":
                    print("收到终端信号 6：开始返回 ID 0。", flush=True)
                    break
                print(f"接物任务已完成，只有输入 6 或发布 {self.delivery_continue_topic} 才会返回 ID 0。", flush=True)
        else:
            print(f"送物失败：{result.message}。已清空导航目标，返回巡航等待指令。", flush=True)
            self.clear_new_task_block("送物失败")
            self.set_state(self.STATE_CRUISE)
            return

        # 接物任务完成后，必须由 6 号信号手动触发回到 0 号点位归位。
        self.run_cruise(auto_return=True, target_pose_id=0)

    def run_wait_person_task(self):
        self.set_state(self.STATE_WAIT_PERSON_TO_POINT)
        self.block_new_tasks_until_pose(self.person_pose_id, "待人任务执行中")
        self.announce("正在寻找静姐")
        print(f"正在寻人，导航至 ID:{self.person_pose_id}", flush=True)
        result = self.navigate_to_pose(
            self.person_pose_id,
            xy_tolerance=self.person_xy_tolerance,
            yaw_tolerance=self.person_yaw_tolerance,
            allow_interrupt=True,
        )
        if result.status == "cancelled":
            rospy.loginfo(result.message)
            self.cancel_task_to_idle("用户按 q 取消待人任务")
            return
        if result.status == "interrupted":
            rospy.loginfo(result.message)
            self.clear_new_task_block("待人去程被打断")
            return
        if not result.ok:
            print(f"待人去程失败：{result.message}。已清空导航目标，返回巡航等待指令。", flush=True)
            self.clear_new_task_block("待人去程失败")
            self.set_state(self.STATE_CRUISE)
            return

        self._person_found_event.clear()
        self.set_state(self.STATE_WAIT_PERSON_RESULT)
        self.post_a4_signal("4", "wait-person-start", pose_id=self.person_pose_id)
        print("已到达寻人点，开始轮询 A4 json 身份识别结果。终端输入 4 或发布 /signal_4 可模拟成功，输入 q 可放弃。", flush=True)
        next_identity_announce_time = 0.0

        while not rospy.is_shutdown():
            a4_text = self.read_latest_a4_text(log_missing=False)
            if a4_text is not None:
                self.announce_a4_person_result(a4_text)
                break

            now = time.monotonic()
            if now >= next_identity_announce_time:
                self.announce("正在身份识别")
                next_identity_announce_time = now + 3.0

            if self._person_found_event.wait(0.2):
                self.announce("找到静姐啦")
                break
            cmd = self.get_next_command(timeout=0.01)
            if cmd == "q":
                self._person_found_event.clear()
                self.cancel_task_to_idle("用户按 q 取消待人任务")
                return
            if cmd is not None:
                print("当前等待寻人结果，仅支持信号 4 或 q。", flush=True)

        # 待人任务完成后回到0号点位归位
        self.run_cruise(auto_return=True, target_pose_id=0)

    def worker_loop(self):
        while not rospy.is_shutdown():
            cmd = self.get_next_command(timeout=0.2)
            if cmd is None:
                continue

            with self._lock:
                state = self.state

            if state == self.STATE_DELIVERING:
                print("送物中，指令不可中断，已忽略。", flush=True)
                continue

            if cmd == "2":
                self.run_cruise(auto_return=False)
            elif cmd == "1":
                self.run_fetch_task()
            elif cmd == "0":
                self.run_wait_person_task()
            elif cmd == "4":
                if state == self.STATE_WAIT_PERSON_RESULT:
                    print("收到终端信号 4：模拟寻人成功。", flush=True)
                    self._person_found_event.set()
                else:
                    print("信号 4 仅在 S6 等待寻人结果时有效。", flush=True)
            elif cmd == "5":
                print("指令 5 仅在 S3 摇操作状态有效。", flush=True)
            elif cmd == "6":
                print("指令 6 仅在接物任务完成后有效。", flush=True)
            elif cmd == "q":
                print("当前没有正在执行的任务，无需取消。", flush=True)


def main() -> int:
    try:
        TaskStateMachine()
        rospy.spin()
    except rospy.ROSInterruptException:
        return 0
    except RuntimeError as exc:
        rospy.logerr(str(exc))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
