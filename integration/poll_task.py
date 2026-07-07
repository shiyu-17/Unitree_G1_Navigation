#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# A1组 对接  
"""
A1 把任务写到服务器 JSON 文件里，A2 每 5 秒去读取一次；如果发现是新任务，
就根据 task_type 转成机器人本地导航信号，然后调用 ROS 服务让机器人执行任务。
轮询远端任务接口，每 5 秒拉取一次：
    http://219.223.206.35:18080/a2/submit.json

判断收到的 JSON 是否是新的任务（通过 task_id 去重，并辅以内容哈希），
若是新任务则按 task_type 调用本地 ROS 服务：
    task_type == "wait_person"  -> rosservice call /signal_pose_nav_service "signal: 0"
    task_type == "fetch_object" -> rosservice call /signal_pose_nav_service "signal: 1"

已处理的 task_id 会持久化到本地，脚本重启后不会重复触发同一任务。
"""

import hashlib
import json
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request
from datetime import datetime

# ---- 远端任务源 ----
TASK_URL = "http://219.223.206.35:18080/a2/submit.json"
HTTP_TIMEOUT = 8  # seconds
POLL_INTERVAL = 5  # seconds

# ---- 本地状态 ----
WORK_DIR = "/home/unitree/Unitree_G1_Navigation"
STATE_DIR = os.path.join(WORK_DIR, "task_archive")
STATE_FILE = os.path.join(STATE_DIR, ".last_task.json")  # 持久化最近一次处理过的任务标记

SERVICE_NAME = "/signal_pose_nav_service"

# task_type -> signal value
TASK_SIGNAL_MAP = {
    "wait_person": 0,
    "fetch_object": 1,
}

# ROS 环境配置（按部署文档要求）
ROS_SETUP_SCRIPT = "/opt/ros/noetic/setup.bash"
WORKSPACE_SETUP_SCRIPT = "/home/unitree/Unitree_G1_Navigation/G1Nav2D/devel/setup.bash"
ROS_MASTER_URI = "http://192.168.1.103:11311"
ROS_IP = "192.168.1.103"


def log(msg: str) -> None:
    print(f"[{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}] {msg}", flush=True)


# ---------- ROS 服务调用 ----------

def build_ros_env_prefix() -> str:
    """生成在 bash 中调用 rosservice 前需要的环境配置命令。"""
    return (
        "set +u +e; "
        f"cd {WORK_DIR}; "
        f"source {ROS_SETUP_SCRIPT}; "
        f"source {WORKSPACE_SETUP_SCRIPT}; "
        f"export ROS_MASTER_URI={ROS_MASTER_URI}; "
        f"export ROS_IP={ROS_IP}; "
        "unset ROS_HOSTNAME"
    )


def call_signal_service(signal_value: int) -> bool:
    """异步调用 rosservice 发送 signal（不阻塞轮询线程）。"""
    sig = int(signal_value)  # 强制转 int，杜绝命令注入
    env_prefix = build_ros_env_prefix()
    ros_cmd = f'rosservice call {SERVICE_NAME} "signal: {sig}"'
    full_cmd = (
        f"{env_prefix}; "
        f'echo "[poll_task] ROS_MASTER_URI=$ROS_MASTER_URI ROS_IP=$ROS_IP"; '
        f"exec {ros_cmd}"
    )

    log(f"调用服务(异步): {ros_cmd}")
    QUICK_CHECK_SEC = 3.0
    try:
        proc = subprocess.Popen(
            ["bash", "-c", full_cmd],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            start_new_session=True,
        )
    except FileNotFoundError:
        log("错误: 未找到 bash，无法执行 rosservice。")
        return False
    except Exception as e:
        log(f"错误: 启动 rosservice 子进程异常: {e}")
        return False

    try:
        rc = proc.wait(timeout=QUICK_CHECK_SEC)
    except subprocess.TimeoutExpired:
        log(f"服务调用已发起，正在后台执行 (pid={proc.pid})。")
        return True

    try:
        stdout = proc.stdout.read().decode("utf-8", "ignore").strip() if proc.stdout else ""
        stderr = proc.stderr.read().decode("utf-8", "ignore").strip() if proc.stderr else ""
    except Exception:
        stdout, stderr = "", ""

    if rc == 0:
        log(f"服务调用快速返回成功: {stdout}")
        return True
    log(f"服务调用失败 (rc={rc})")
    if stdout:
        log(f"  stdout: {stdout}")
    if stderr:
        log(f"  stderr: {stderr}")
    return False


# ---------- 远端任务拉取 ----------

def fetch_remote_task():
    """从远端拉取 JSON。

    返回 (data: dict | None, raw_bytes: bytes | None)。
    任何网络/解析错误都返回 (None, None) 并打日志，不抛出。
    """
    req = urllib.request.Request(
        TASK_URL,
        headers={
            "Accept": "application/json",
            "User-Agent": "G1NavPoller/1.0",
            "Cache-Control": "no-cache",
        },
    )
    try:
        with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT) as resp:
            status = resp.getcode()
            raw = resp.read()
        if status != 200:
            log(f"HTTP 状态非 200: {status}")
            return None, None
    except urllib.error.HTTPError as e:
        log(f"HTTP 错误: {e.code} {e.reason}")
        return None, None
    except urllib.error.URLError as e:
        log(f"网络错误: {e.reason}")
        return None, None
    except (TimeoutError, ConnectionError) as e:
        log(f"连接异常: {e}")
        return None, None
    except Exception as e:
        log(f"拉取远端任务异常: {e}")
        return None, None

    try:
        data = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        log(f"JSON 解析失败: {e}; 原始内容前200字节: {raw[:200]!r}")
        return None, None

    if not isinstance(data, dict):
        log(f"返回不是 JSON 对象，忽略: type={type(data).__name__}")
        return None, None
    return data, raw


def content_hash(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


# ---------- 已处理任务的持久化 ----------

def load_last_marker() -> dict:
    """读取上次处理过的任务标记: {task_id, content_hash, ts}"""
    try:
        with open(STATE_FILE, "r", encoding="utf-8") as f:
            return json.load(f)
    except (FileNotFoundError, json.JSONDecodeError, OSError):
        return {}


def save_last_marker(marker: dict) -> None:
    try:
        os.makedirs(STATE_DIR, exist_ok=True)
        tmp = STATE_FILE + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(marker, f, ensure_ascii=False, indent=2)
        os.replace(tmp, STATE_FILE)
    except OSError as e:
        log(f"保存任务标记失败: {e}")


def archive_payload(raw: bytes, task_id: str) -> None:
    """把这次拿到的任务 JSON 备份到 task_archive 目录。"""
    try:
        os.makedirs(STATE_DIR, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        safe_id = "".join(c if c.isalnum() or c in "-_" else "_" for c in str(task_id))[:64]
        dst = os.path.join(STATE_DIR, f"task_{ts}_{safe_id}.json")
        with open(dst, "wb") as f:
            f.write(raw)
        log(f"已归档: {dst}")
    except OSError as e:
        log(f"归档失败: {e}")


# ---------- 任务处理 ----------

def is_new_task(data: dict, raw: bytes, last_marker: dict) -> bool:
    """优先按 task_id 判断是否新任务，没有 task_id 时退化到内容哈希。"""
    task_id = data.get("task_id")
    last_id = last_marker.get("task_id")
    last_hash = last_marker.get("content_hash")
    cur_hash = content_hash(raw)

    if task_id:
        return task_id != last_id
    return cur_hash != last_hash


def process_task(data: dict, raw: bytes) -> dict:
    """处理任务，返回新的标记 dict。"""
    task_id = data.get("task_id", "<unknown>")
    task_type = data.get("task_type")
    log(f"检测到新任务: task_id={task_id}, task_type={task_type}")

    archive_payload(raw, task_id)

    if task_type in TASK_SIGNAL_MAP:
        signal_value = TASK_SIGNAL_MAP[task_type]
        log(f"task_type='{task_type}' -> 发送 signal {signal_value}")
        call_signal_service(signal_value)
    else:
        log(f"未知 task_type='{task_type}'，跳过服务调用。")

    return {
        "task_id": task_id,
        "content_hash": content_hash(raw),
        "ts": datetime.now().isoformat(timespec="seconds"),
    }


# ---------- 主循环 ----------

def main() -> int:
    log(f"开始轮询: {TASK_URL} (间隔 {POLL_INTERVAL}s)")
    last_marker = load_last_marker()
    if last_marker:
        log(f"加载历史标记: task_id={last_marker.get('task_id')}, "
            f"ts={last_marker.get('ts')}")

    while True:
        try:
            data, raw = fetch_remote_task()
            if data is not None and raw is not None:
                if is_new_task(data, raw, last_marker):
                    last_marker = process_task(data, raw)
                    save_last_marker(last_marker)
                # else: 没变化，静默
            time.sleep(POLL_INTERVAL)
        except KeyboardInterrupt:
            log("收到中断信号，退出。")
            return 0
        except Exception as e:
            log(f"轮询循环发生异常: {e}")
            time.sleep(POLL_INTERVAL)


if __name__ == "__main__":
    sys.exit(main())
