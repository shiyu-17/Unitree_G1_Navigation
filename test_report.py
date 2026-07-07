#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
独立通讯测试脚本（不依赖 ROS / 机器人）。

作用：把 pull_task_report.py 会上报的 4 种报文依次 POST 到远端，
并打印每条的 HTTP 状态码与响应内容，用来验证「能不能传过去 / 报文格式对不对」。

用法：
    python3 test_report.py                      # 用默认地址
    python3 test_report.py http://10.113.56.215:8004/        # 指定完整地址
    python3 test_report.py http://10.113.56.215:8004/status  # 指定路径
"""

import json
import sys
import urllib.error
import urllib.request
from datetime import datetime

DEFAULT_URL = "http://10.113.56.215:8004/"
TIMEOUT = 5.0

# 与 pull_task_report.py 中 report_stage 完全一致的 4 种报文
STAGES = [
    {"signal": 1, "stage": "arrived_before_grab", "task_type": "fetch_object", "desc": "① 导航到达抓取物体前"},
    {"signal": 2, "stage": "grabbed_start_nav", "task_type": "fetch_object", "desc": "② 抓取物体后准备开始导航"},
    {"signal": 3, "stage": "task_end", "task_type": "fetch_object", "desc": "③ 接物任务整体结束"},
    {"signal": 3, "stage": "task_end", "task_type": "wait_person", "desc": "③ 待人任务结束（找到徐静）"},
]


def send_one(url: str, item: dict) -> bool:
    payload = {
        "signal": item["signal"],
        "stage": item["stage"],
        "task_type": item["task_type"],
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "node": "pull_task_orchestrator",
    }
    body = json.dumps(payload, ensure_ascii=False)
    print(f"\n=== 发送 {item['desc']} ===")
    print(f"  -> {url}")
    print(f"  payload: {body}")

    try:
        req = urllib.request.Request(
            url,
            data=body.encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "User-Agent": "G1PullTaskReporter/1.0",
            },
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=TIMEOUT) as resp:
            code = resp.getcode()
            resp_body = resp.read().decode("utf-8", "ignore").strip()
        print(f"  [成功] HTTP {code}; resp: {resp_body[:300]}")
        return True
    except urllib.error.HTTPError as exc:
        print(f"  [HTTP错误] {exc.code} {exc.reason}")
        return False
    except urllib.error.URLError as exc:
        print(f"  [连接失败] {exc.reason} （检查地址/端口/网络/防火墙）")
        return False
    except Exception as exc:
        print(f"  [异常] {exc}")
        return False


def main() -> int:
    url = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_URL
    print(f"目标地址: {url}")
    print(f"超时: {TIMEOUT}s, 共 {len(STAGES)} 条报文")

    ok_count = 0
    for item in STAGES:
        if send_one(url, item):
            ok_count += 1

    print(f"\n===== 测试结束: 成功 {ok_count}/{len(STAGES)} 条 =====")
    return 0 if ok_count == len(STAGES) else 1


if __name__ == "__main__":
    sys.exit(main())
