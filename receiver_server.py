#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
接收端测试服务器（不依赖任何第三方库，纯标准库）。

用途：在接收方机器（如 10.113.56.215）上运行，接收 pull_task_report.py / test_report.py
发来的状态上报报文，并打印出来，用于联调验证通讯是否成功。

特点：
- 接收任意路径上的 POST，避免再因「路径不对」返回 404（方便先把通讯跑通）。
- GET 任意路径返回一个简单的存活提示。
- 收到的 JSON 会解析并打印到终端。

用法：
    python3 receiver_server.py                 # 默认监听 0.0.0.0:8004
    python3 receiver_server.py 8004            # 指定端口
    python3 receiver_server.py 8004 0.0.0.0    # 指定端口和绑定地址
"""

import json
import sys
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


def log(msg: str) -> None:
    print(f"[{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}] {msg}", flush=True)


class ReportHandler(BaseHTTPRequestHandler):
    server_version = "G1ReportReceiver/1.0"

    # 关闭默认的访问日志（我们自己打更清晰的日志）
    def log_message(self, fmt, *args):
        return

    def _send_json(self, code: int, payload: dict):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        log(f"收到 GET {self.path}  from {self.client_address[0]}")
        self._send_json(200, {
            "ok": True,
            "msg": "G1 报文接收服务存活中，请用 POST 发送 JSON 报文",
            "path": self.path,
        })

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0) or 0)
        raw = self.rfile.read(length) if length > 0 else b""

        log("=" * 60)
        log(f"收到 POST {self.path}  from {self.client_address[0]}")
        log(f"  Content-Type: {self.headers.get('Content-Type')}")
        log(f"  原始 body: {raw.decode('utf-8', 'ignore')}")

        parsed = None
        try:
            parsed = json.loads(raw.decode("utf-8")) if raw else None
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            log(f"  [警告] JSON 解析失败: {exc}")

        if isinstance(parsed, dict):
            log("  解析成功，字段如下：")
            log(f"    signal    = {parsed.get('signal')}")
            log(f"    stage     = {parsed.get('stage')}")
            log(f"    task_type = {parsed.get('task_type')}")
            log(f"    timestamp = {parsed.get('timestamp')}")
            log(f"    node      = {parsed.get('node')}")

        self._send_json(200, {
            "ok": True,
            "received": parsed,
            "server_time": datetime.now().isoformat(timespec="seconds"),
        })


def main() -> int:
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8004
    host = sys.argv[2] if len(sys.argv) > 2 else "0.0.0.0"

    httpd = ThreadingHTTPServer((host, port), ReportHandler)
    log(f"接收服务已启动: http://{host}:{port}/")
    log("等待报文中... (任意路径的 POST 都会被接收，Ctrl+C 退出)")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        log("收到中断，正在关闭服务...")
    finally:
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
