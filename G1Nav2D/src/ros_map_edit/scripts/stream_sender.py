"""Robot-side streaming gateway: 2x ROS video -> HTTP MJPEG server + audio + dispatch.

Adopts the communication patterns from online_gateway_streaming.py:
  - MJPEG HTTP server for dual video streams (like MjpegStreamServer)
    → receiver accesses http://host:port/video_head.mjpg  (head camera)
    → receiver accesses http://host:port/video_down.mjpg  (down camera)
  - HTTP streaming for audio receive  (requests.get(stream=True) + iter_content)
  - HTTP POST + SCP for result dispatch
  - argparse for flexible configuration
  - Robust logging & retry logic
"""
from __future__ import annotations

import argparse
import io
import json
import logging
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer, ThreadingHTTPServer
from pathlib import Path
from typing import Dict, Optional, Tuple

import cv2
import numpy as np
import requests
import rospy
from sensor_msgs.msg import Image

# ---------------------------------------------------------------------------
#  Logging
# ---------------------------------------------------------------------------
LOGGER = logging.getLogger(__name__)
DEFAULT_REALSENSE_SERIAL = "243322071448"


def configure_logging(verbose: bool):
    root = logging.getLogger()
    root.handlers.clear()
    handler = logging.StreamHandler()
    handler.setFormatter(logging.Formatter("%(asctime)s [%(levelname)s] %(message)s"))
    root.addHandler(handler)
    root.setLevel(logging.DEBUG if verbose else logging.INFO)


# ---------------------------------------------------------------------------
#  Argparse
# ---------------------------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser(description="Robot-side dual-stream gateway (MJPEG HTTP)")

    # -- Video / MJPEG HTTP server --
    p.add_argument("--host", default="0.0.0.0",
                   help="MJPEG HTTP server bind host (default: 0.0.0.0)")
    p.add_argument("--public-host", default=None,
                   help="Public host for display URLs (default: auto-detect or --host)")
    p.add_argument("--head-port", type=int, default=18080,
                   help="Head camera MJPEG HTTP port (default: 18080)")
    p.add_argument("--down-port", type=int, default=18081,
                   help="Down camera MJPEG HTTP port (default: 18081)")

    # -- Head camera --
    p.add_argument("--head-device", default="/dev/video10",
                   help="V4L2 device path for head camera (default: /dev/video10)")
    p.add_argument("--head-topic", default="/d455/color/image_raw",
                   help="ROS image topic for head camera (overrides --head-device if set)")
    p.add_argument("--head-size", default="960,720",
                   help="Head camera output resolution W,H (default: 960,720)")

    # -- Down camera --
    p.add_argument("--down-device", default="/dev/video10",
                   help="V4L2 device path for down camera (default: /dev/video4)")
    p.add_argument("--down-topic", default=None,
                   help="ROS image topic for down camera (overrides --down-device if set)")
    p.add_argument("--down-size", default="960,720",
                   help="Down camera output resolution W,H (default: 960,720)")

    # -- Common video params --
    p.add_argument("--target-fps", type=int, default=15,
                   help="Target video FPS (default: 15)")
    p.add_argument("--jpeg-quality", type=int, default=80,
                   help="JPEG encode quality 0-100 (default: 80)")

    # -- Optional RGB-D RealSense stream --
    p.add_argument("--enable-rgbd", action="store_true",
                   help="Enable aligned RealSense RGB-D HTTP endpoints.")
    p.add_argument("--rgbd-port", type=int, default=18082,
                   help="RGB-D HTTP port (default: 18082)")
    p.add_argument("--rgbd-serial", default=DEFAULT_REALSENSE_SERIAL,
                   help="RealSense serial number. Empty string lets librealsense choose.")
    p.add_argument("--rgbd-color-device", default="/dev/video10",
                   help="Operator label for the color node associated with this RGB-D camera.")
    p.add_argument("--rgbd-width", type=int, default=640)
    p.add_argument("--rgbd-height", type=int, default=480)
    p.add_argument("--rgbd-fps", type=int, default=30,
                   help="RealSense capture FPS (default: 30)")
    p.add_argument("--rgbd-depth-min", type=float, default=0.05,
                   help="Minimum depth in meters for preview colorization.")
    p.add_argument("--rgbd-depth-max", type=float, default=2.0,
                   help="Maximum depth in meters for preview colorization.")

    # -- Audio HTTP streaming --
    p.add_argument("--audio-stream-url", default=None,
                   help="HTTP URL for audio PCM stream")
    p.add_argument("--sample-rate", type=int, default=16000)
    p.add_argument("--audio-chunk-size", type=int, default=4096)
    p.add_argument("--audio-reconnect-delay", type=float, default=1.0)

    # -- Dispatch: HTTP POST --
    p.add_argument("--a2-endpoint", default=None)
    p.add_argument("--a4-endpoint", default=None)
    p.add_argument("--a4-text-endpoint", default=None)
    p.add_argument("--a4-api-key", default="my-secret-key")

    # -- Dispatch: SCP --
    p.add_argument("--a2-scp-target", default=None)
    p.add_argument("--a2-json-path", default="/tmp/a1_latest_task.json")
    p.add_argument("--a4-scp-target", default=None)
    p.add_argument("--a4-json-path", default="/tmp/a1_latest_a4_task.json")

    # -- General --
    p.add_argument("--post-timeout", type=float, default=3.0)
    p.add_argument("-v", "--verbose", action="store_true")
    return p.parse_args()


# ---------------------------------------------------------------------------
#  Per-stream JPEG buffer
# ---------------------------------------------------------------------------
class StreamBuffer:
    """Thread-safe buffer for one video stream's latest JPEG frame."""

    def __init__(self, name: str):
        self.name = name
        self._lock = threading.Lock()
        self._jpeg: Optional[bytes] = None
        self._stamp: Optional[float] = None

    def update(self, jpeg: bytes, stamp: float):
        with self._lock:
            self._jpeg = jpeg
            self._stamp = stamp

    def get(self):
        with self._lock:
            if self._jpeg is None:
                return None, None
            return self._jpeg, self._stamp


# Global stream buffers: name -> StreamBuffer
_stream_buffers: Dict[str, StreamBuffer] = {}


def get_stream_buffer(name: str) -> StreamBuffer:
    if name not in _stream_buffers:
        _stream_buffers[name] = StreamBuffer(name)
    return _stream_buffers[name]


# ---------------------------------------------------------------------------
#  ROS Image handling
# ---------------------------------------------------------------------------
def image_msg_to_bgr(msg: Image) -> np.ndarray:
    if msg.encoding not in ("bgr8", "rgb8", "mono8", "bgra8", "rgba8"):
        raise ValueError(f"unsupported image encoding: {msg.encoding}")

    channels = {
        "mono8": 1, "bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4,
    }[msg.encoding]
    row = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    image = row[:, :msg.width * channels]

    if channels == 1:
        image = image.reshape(msg.height, msg.width)
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

    image = image.reshape(msg.height, msg.width, channels)
    if msg.encoding == "rgb8":
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if msg.encoding == "bgra8":
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    if msg.encoding == "rgba8":
        return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
    return image.copy()


def make_image_callback(stream_name: str, output_size: tuple, jpeg_quality: int):
    """Create a ROS image callback for a specific stream."""
    buf = get_stream_buffer(stream_name)

    def callback(msg: Image):
        try:
            frame = image_msg_to_bgr(msg)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "[%s] Image conversion failed: %s",
                                   stream_name, exc)
            return
        frame = cv2.resize(frame, output_size)
        ok, encoded = cv2.imencode(".jpg", frame,
                                   [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_quality])
        if not ok:
            return
        stamp = msg.header.stamp.to_sec() if msg.header.stamp else time.time()
        buf.update(encoded.tobytes(), stamp)

    return callback


# ---------------------------------------------------------------------------
#  MJPEG HTTP Server  (single stream per port)
# ---------------------------------------------------------------------------
class SingleMjpegHandler(BaseHTTPRequestHandler):
    """HTTP handler serving one MJPEG stream on a dedicated port.

    Routes:
      /video.mjpg  → MJPEG live stream
      /video.jpg   → JPEG snapshot
      /             → simple index page
    """

    def log_message(self, format, *args):
        LOGGER.debug("HTTP %s", format % args)

    def do_GET(self):
        path = self.path.rstrip("/")

        if path == "/video.mjpg":
            self._serve_mjpeg()
        elif path == "/video.jpg":
            self._serve_snapshot()
        elif path == "" or path == "/":
            self._serve_index()
        else:
            self.send_response(404)
            self.end_headers()

    def _serve_index(self):
        stream_name = self.server.stream_name  # type: ignore[attr-defined]
        host = self.headers.get("Host", f"localhost:{self.server.server_port}")
        html = f"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>{stream_name} Camera</title>
<style>
body {{ background:#111; color:#eee; font-family:sans-serif; text-align:center; }}
h1 {{ margin-top:20px; }}
img {{ border:2px solid #333; margin:10px; max-width:95%; }}
</style></head><body>
<h1>{stream_name} Camera</h1>
<img src="http://{host}/video.mjpg" />
</body></html>"""
        data = html.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _serve_snapshot(self):
        stream_name = self.server.stream_name  # type: ignore[attr-defined]
        buf = get_stream_buffer(stream_name)
        jpeg, _ = buf.get()
        if jpeg is None:
            self.send_response(503)
            self.end_headers()
            self.wfile.write(b"No frame available yet")
            return
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(jpeg)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(jpeg)

    def _serve_mjpeg(self):
        stream_name = self.server.stream_name  # type: ignore[attr-defined]
        buf = get_stream_buffer(stream_name)
        self.send_response(200)
        self.send_header("Content-Type",
                         "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()

        frame_interval = 1.0 / self.server.target_fps  # type: ignore[attr-defined]
        last_stamp = None

        try:
            while not rospy.is_shutdown():
                jpeg, stamp = buf.get()
                if jpeg is None or stamp == last_stamp:
                    time.sleep(0.01)
                    continue
                last_stamp = stamp

                header = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    b"Content-Length: " + str(len(jpeg)).encode() + b"\r\n\r\n"
                )
                try:
                    self.wfile.write(header + jpeg + b"\r\n")
                    self.wfile.flush()
                except BrokenPipeError:
                    break

                sleep_time = frame_interval - 0.002
                if sleep_time > 0:
                    time.sleep(sleep_time)
        except Exception:
            pass


class MjpegStreamServer:
    def __init__(self, host: str = "0.0.0.0", port: int = 18080,
                 stream_name: str = "head", target_fps: int = 15):
        self.host = host
        self.port = port
        self.stream_name = stream_name
        self.target_fps = target_fps
        self._server: Optional[HTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    def start(self):
        self._server = HTTPServer((self.host, self.port), SingleMjpegHandler)
        self._server.target_fps = self.target_fps  # type: ignore[attr-defined]
        self._server.stream_name = self.stream_name  # type: ignore[attr-defined]
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def stop(self):
        if self._server is not None:
            self._server.shutdown()
            self._server = None


# ---------------------------------------------------------------------------
#  Optional RealSense RGB-D HTTP server
# ---------------------------------------------------------------------------
class RgbdFrameBuffer:
    """Thread-safe buffer for latest aligned RGB-D frame."""

    def __init__(self):
        self._lock = threading.Lock()
        self._stamp: Optional[float] = None
        self._color_bgr: Optional[np.ndarray] = None
        self._depth_raw: Optional[np.ndarray] = None
        self._depth_scale: Optional[float] = None
        self._intrinsics: Optional[dict] = None
        self._color_jpeg: Optional[bytes] = None
        self._depth_jpeg: Optional[bytes] = None
        self._depth_png: Optional[bytes] = None

    def update(
        self,
        color_bgr: np.ndarray,
        depth_raw: np.ndarray,
        depth_scale: float,
        intrinsics: dict,
        color_jpeg: bytes,
        depth_jpeg: bytes,
        depth_png: bytes,
        stamp: float,
    ):
        with self._lock:
            self._color_bgr = color_bgr.copy()
            self._depth_raw = depth_raw.copy()
            self._depth_scale = float(depth_scale)
            self._intrinsics = dict(intrinsics)
            self._color_jpeg = color_jpeg
            self._depth_jpeg = depth_jpeg
            self._depth_png = depth_png
            self._stamp = float(stamp)

    def jpeg(self, name: str) -> Tuple[Optional[bytes], Optional[float]]:
        with self._lock:
            if name == "color":
                return self._color_jpeg, self._stamp
            if name == "depth":
                return self._depth_jpeg, self._stamp
            return None, None

    def depth_png(self) -> Tuple[Optional[bytes], Optional[float]]:
        with self._lock:
            return self._depth_png, self._stamp

    def info(self) -> Optional[dict]:
        with self._lock:
            if self._stamp is None or self._color_bgr is None or self._depth_raw is None:
                return None
            depth_m = self._depth_raw.astype(np.float32) * float(self._depth_scale)
            valid = depth_m[np.isfinite(depth_m) & (depth_m > 0.0)]
            return {
                "stamp": self._stamp,
                "color_shape": list(self._color_bgr.shape),
                "depth_shape": list(self._depth_raw.shape),
                "depth_dtype": str(self._depth_raw.dtype),
                "depth_scale": self._depth_scale,
                "intrinsics": self._intrinsics,
                "valid_depth_count": int(valid.size),
                "valid_depth_min_m": float(np.min(valid)) if valid.size else None,
                "valid_depth_max_m": float(np.max(valid)) if valid.size else None,
                "valid_depth_median_m": float(np.median(valid)) if valid.size else None,
            }

    def npz(self) -> Tuple[Optional[bytes], Optional[float]]:
        with self._lock:
            if (
                self._stamp is None
                or self._color_bgr is None
                or self._depth_raw is None
                or self._depth_scale is None
                or self._intrinsics is None
            ):
                return None, None
            buf = io.BytesIO()
            np.savez_compressed(
                buf,
                color_bgr=self._color_bgr,
                depth_raw=self._depth_raw,
                depth_scale=np.asarray(self._depth_scale, dtype=np.float64),
                fx=np.asarray(self._intrinsics["fx"], dtype=np.float64),
                fy=np.asarray(self._intrinsics["fy"], dtype=np.float64),
                cx=np.asarray(self._intrinsics["cx"], dtype=np.float64),
                cy=np.asarray(self._intrinsics["cy"], dtype=np.float64),
                stamp=np.asarray(self._stamp, dtype=np.float64),
            )
            return buf.getvalue(), self._stamp


RGBD_BUFFER = RgbdFrameBuffer()


def encode_jpeg(frame: np.ndarray, quality: int) -> Optional[bytes]:
    ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        return None
    return encoded.tobytes()


def encode_depth_png(depth_raw: np.ndarray) -> Optional[bytes]:
    ok, encoded = cv2.imencode(".png", depth_raw)
    if not ok:
        return None
    return encoded.tobytes()


def colorize_depth(depth_raw: np.ndarray, depth_scale: float, depth_min: float, depth_max: float) -> np.ndarray:
    depth_m = depth_raw.astype(np.float32) * float(depth_scale)
    valid = np.isfinite(depth_m) & (depth_m > 0.0)
    normalized = np.zeros(depth_m.shape, dtype=np.uint8)
    span = max(depth_max - depth_min, 1e-6)
    normalized[valid] = np.clip((depth_m[valid] - depth_min) * 255.0 / span, 0, 255).astype(np.uint8)
    colorized = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
    colorized[~valid] = (0, 0, 0)
    return colorized


def realsense_rgbd_capture_loop(args):
    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        LOGGER.error("pyrealsense2 is required for RGB-D streaming: %s", exc)
        return

    pipeline = rs.pipeline()
    config = rs.config()
    if args.rgbd_serial:
        config.enable_device(args.rgbd_serial)
    config.enable_stream(rs.stream.depth, args.rgbd_width, args.rgbd_height, rs.format.z16, args.rgbd_fps)
    config.enable_stream(rs.stream.color, args.rgbd_width, args.rgbd_height, rs.format.bgr8, args.rgbd_fps)

    LOGGER.info(
        "RGB-D RealSense starting: serial=%s color_label=%s size=%dx%d fps=%d",
        args.rgbd_serial or "(auto)",
        args.rgbd_color_device,
        args.rgbd_width,
        args.rgbd_height,
        args.rgbd_fps,
    )
    try:
        profile = pipeline.start(config)
    except Exception as exc:
        LOGGER.error("RGB-D RealSense start failed: %s", exc)
        return

    align = rs.align(rs.stream.color)
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = float(depth_sensor.get_depth_scale())
    frame_interval = 1.0 / max(args.target_fps, 1)
    last_publish = 0.0

    try:
        while not rospy.is_shutdown():
            frames = align.process(pipeline.wait_for_frames(5000))
            depth_frame = frames.get_depth_frame()
            color_frame = frames.get_color_frame()
            if not depth_frame or not color_frame:
                LOGGER.warning("RGB-D missing color/depth frame")
                continue

            now = time.time()
            if now - last_publish < frame_interval:
                continue
            last_publish = now

            intr = color_frame.profile.as_video_stream_profile().get_intrinsics()
            intrinsics = {
                "width": int(intr.width),
                "height": int(intr.height),
                "fx": float(intr.fx),
                "fy": float(intr.fy),
                "cx": float(intr.ppx),
                "cy": float(intr.ppy),
                "model": str(intr.model),
                "coeffs": [float(value) for value in intr.coeffs],
            }
            color_bgr = np.asanyarray(color_frame.get_data()).copy()
            depth_raw = np.asanyarray(depth_frame.get_data()).copy()
            depth_preview = colorize_depth(depth_raw, depth_scale, args.rgbd_depth_min, args.rgbd_depth_max)

            color_jpeg = encode_jpeg(color_bgr, args.jpeg_quality)
            depth_jpeg = encode_jpeg(depth_preview, args.jpeg_quality)
            depth_png = encode_depth_png(depth_raw)
            if color_jpeg is None or depth_jpeg is None or depth_png is None:
                LOGGER.warning("RGB-D frame encoding failed")
                continue

            stamp = color_frame.get_timestamp() / 1000.0 if color_frame.get_timestamp() else now
            RGBD_BUFFER.update(
                color_bgr,
                depth_raw,
                depth_scale,
                intrinsics,
                color_jpeg,
                depth_jpeg,
                depth_png,
                stamp,
            )
    except Exception as exc:
        LOGGER.error("RGB-D capture stopped after error: %s", exc)
    finally:
        pipeline.stop()
        LOGGER.info("RGB-D RealSense pipeline stopped")


class RgbdHttpHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        LOGGER.debug("RGB-D HTTP %s", format % args)

    def do_GET(self):
        path = self.path.split("?", 1)[0].rstrip("/") or "/"
        if path == "/":
            self._serve_index()
        elif path == "/color.mjpg":
            self._serve_mjpeg("color")
        elif path == "/depth.mjpg":
            self._serve_mjpeg("depth")
        elif path == "/color.jpg":
            self._serve_jpeg("color")
        elif path == "/depth.jpg":
            self._serve_jpeg("depth")
        elif path == "/depth_raw.png":
            self._serve_depth_png()
        elif path == "/rgbd.npz":
            self._serve_npz()
        elif path == "/info.json":
            self._serve_info()
        else:
            self.send_response(404)
            self.end_headers()
            self.wfile.write(b"Not found")

    def _serve_index(self):
        host = self.headers.get("Host", f"localhost:{self.server.server_port}")
        info = RGBD_BUFFER.info()
        info_html = ""
        if info is not None:
            info_html = (
                f"<p>depth_scale: {info['depth_scale']} | "
                f"color: {info['color_shape']} | depth: {info['depth_shape']}</p>"
            )
        html = f"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>RGB-D Stream</title>
<style>
body {{ background:#111; color:#eee; font-family:sans-serif; text-align:center; }}
.row {{ display:flex; gap:12px; justify-content:center; flex-wrap:wrap; }}
img {{ border:2px solid #333; max-width:48%; min-width:320px; }}
a {{ color:#8cf; }}
</style></head><body>
<h1>RGB-D Stream</h1>
{info_html}
<div class="row">
  <div><h2>Color</h2><img src="http://{host}/color.mjpg"></div>
  <div><h2>Aligned Depth Preview</h2><img src="http://{host}/depth.mjpg"></div>
</div>
<p>
  <a href="/color.jpg">color.jpg</a> |
  <a href="/depth.jpg">depth.jpg</a> |
  <a href="/depth_raw.png">depth_raw.png</a> |
  <a href="/rgbd.npz">rgbd.npz</a> |
  <a href="/info.json">info.json</a>
</p>
</body></html>"""
        data = html.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _serve_jpeg(self, name: str):
        jpeg, _ = RGBD_BUFFER.jpeg(name)
        if jpeg is None:
            self._serve_unavailable()
            return
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(jpeg)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(jpeg)

    def _serve_depth_png(self):
        png, _ = RGBD_BUFFER.depth_png()
        if png is None:
            self._serve_unavailable()
            return
        self.send_response(200)
        self.send_header("Content-Type", "image/png")
        self.send_header("Content-Length", str(len(png)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(png)

    def _serve_npz(self):
        payload, _ = RGBD_BUFFER.npz()
        if payload is None:
            self._serve_unavailable()
            return
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Content-Disposition", 'attachment; filename="rgbd_latest.npz"')
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(payload)

    def _serve_info(self):
        info = RGBD_BUFFER.info()
        if info is None:
            self._serve_unavailable()
            return
        data = json.dumps(info, ensure_ascii=False, indent=2).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(data)

    def _serve_mjpeg(self, name: str):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()

        interval = 1.0 / max(int(self.server.target_fps), 1)  # type: ignore[attr-defined]
        last_stamp = None
        while not rospy.is_shutdown():
            jpeg, stamp = RGBD_BUFFER.jpeg(name)
            if jpeg is None or stamp == last_stamp:
                time.sleep(0.01)
                continue
            last_stamp = stamp
            header = (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n"
                b"Content-Length: " + str(len(jpeg)).encode("ascii") + b"\r\n\r\n"
            )
            try:
                self.wfile.write(header + jpeg + b"\r\n")
                self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                break
            time.sleep(max(interval - 0.002, 0.0))

    def _serve_unavailable(self):
        self.send_response(503)
        self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.end_headers()
        self.wfile.write(b"No RGB-D frame available yet")


class RgbdStreamServer:
    def __init__(self, host: str = "0.0.0.0", port: int = 18082, target_fps: int = 15):
        self.host = host
        self.port = port
        self.target_fps = target_fps
        self._server: Optional[ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    def start(self):
        self._server = ThreadingHTTPServer((self.host, self.port), RgbdHttpHandler)
        self._server.target_fps = self.target_fps  # type: ignore[attr-defined]
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def stop(self):
        if self._server is not None:
            self._server.shutdown()
            self._server = None


# ---------------------------------------------------------------------------
#  Dispatcher  (mirrors TeamDispatcher)
# ---------------------------------------------------------------------------
class Dispatcher:
    def __init__(self, a2_endpoint=None, a4_endpoint=None, *,
                 a2_scp_target=None, a2_json_path="/tmp/a1_latest_task.json",
                 a4_scp_target=None, a4_json_path="/tmp/a1_latest_a4_task.json",
                 a4_text_endpoint=None, a4_api_key="my-secret-key",
                 timeout=3.0):
        self.a2_endpoint = a2_endpoint
        self.a4_endpoint = a4_endpoint
        self.a2_scp_target = a2_scp_target
        self.a2_json_path = a2_json_path
        self.a4_scp_target = a4_scp_target
        self.a4_json_path = a4_json_path
        self.a4_text_endpoint = a4_text_endpoint
        self.a4_api_key = a4_api_key
        self.timeout = timeout

    def _post_json(self, url: str, data: dict) -> dict:
        try:
            r = requests.post(url, json=data, timeout=self.timeout)
            LOGGER.info("POST %s -> %s", url, r.status_code)
            return {"status": r.status_code}
        except Exception as exc:
            LOGGER.warning("POST %s failed: %s", url, exc)
            return {"error": str(exc)}

    def _post_a4_text(self, data: dict) -> dict:
        if not self.a4_text_endpoint:
            return {}
        text = data.get("response_text", "")
        try:
            r = requests.post(
                self.a4_text_endpoint,
                json={"text": text, "api_key": self.a4_api_key},
                timeout=self.timeout,
            )
            LOGGER.info("A4 text POST -> %s", r.status_code)
            return {"status": r.status_code}
        except Exception as exc:
            LOGGER.warning("A4 text POST failed: %s", exc)
            return {"error": str(exc)}

    def _scp_json(self, data: dict, local_path: str, remote_target: str) -> dict:
        try:
            Path(local_path).parent.mkdir(parents=True, exist_ok=True)
            with open(local_path, "w") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            subprocess.run(
                ["scp", "-o", "StrictHostKeyChecking=no",
                 "-o", "UserKnownHostsFile=/dev/null",
                 local_path, remote_target],
                check=True, timeout=self.timeout,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            LOGGER.info("SCP %s -> %s", local_path, remote_target)
            return {"status": "sent"}
        except Exception as exc:
            LOGGER.warning("SCP %s -> %s failed: %s", local_path, remote_target, exc)
            return {"error": str(exc)}

    def dispatch(self, data: dict) -> dict:
        results = {}
        if self.a2_endpoint:
            results["a2_post"] = self._post_json(self.a2_endpoint, data)
        if self.a4_endpoint:
            results["a4_post"] = self._post_json(self.a4_endpoint, data)
        if self.a4_text_endpoint:
            results["a4_text"] = self._post_a4_text(data)
        if self.a2_scp_target:
            results["a2_scp"] = self._scp_json(data, self.a2_json_path, self.a2_scp_target)
        if self.a4_scp_target:
            results["a4_scp"] = self._scp_json(data, self.a4_json_path, self.a4_scp_target)
        return results


# ---------------------------------------------------------------------------
#  V4L2 device capture thread
# ---------------------------------------------------------------------------
def _device_to_index(device: str):
    """Convert /dev/videoN path to integer index N for OpenCV."""
    import re
    m = re.match(r"/dev/video(\d+)", device)
    if m:
        return int(m.group(1))
    try:
        return int(device)
    except ValueError:
        return device


def v4l2_capture_loop(device: str, stream_name: str, output_size: tuple,
                      jpeg_quality: int, target_fps: int):
    """Read frames from a V4L2 device (e.g. /dev/video10) and update StreamBuffer."""
    buf = get_stream_buffer(stream_name)
    dev_index = _device_to_index(device)
    cap = cv2.VideoCapture(dev_index, cv2.CAP_V4L2)
    if not cap.isOpened():
        LOGGER.error("[%s] Failed to open device: %s (index=%s)", stream_name, device, dev_index)
        return

    # Try to set resolution and FPS
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, output_size[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, output_size[1])
    cap.set(cv2.CAP_PROP_FPS, target_fps)

    frame_interval = 1.0 / target_fps
    LOGGER.info("[%s] V4L2 capture started: %s (index=%s)", stream_name, device, dev_index)

    while not rospy.is_shutdown():
        ret, frame = cap.read()
        if not ret:
            LOGGER.warning("[%s] Frame read failed, reconnecting: %s",
                           stream_name, device)
            cap.release()
            time.sleep(1.0)
            cap = cv2.VideoCapture(dev_index, cv2.CAP_V4L2)
            if not cap.isOpened():
                LOGGER.error("[%s] Reconnect failed: %s", stream_name, device)
                time.sleep(2.0)
                continue
            continue

        frame = cv2.resize(frame, output_size)
        ok, encoded = cv2.imencode(".jpg", frame,
                                   [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_quality])
        if ok:
            buf.update(encoded.tobytes(), time.time())

        elapsed = time.time() - time.time()  # will be recalculated below
        # Simple frame rate control
        time.sleep(max(0, frame_interval - 0.005))

    cap.release()
    LOGGER.info("[%s] V4L2 capture stopped: %s", stream_name, device)


# ---------------------------------------------------------------------------
#  Audio HTTP streaming
# ---------------------------------------------------------------------------
def audio_stream_loop(audio_url: str, sample_rate: int, chunk_size: int,
                      reconnect_delay: float, dispatcher: Dispatcher):
    audio_buffer = bytearray()
    log_interval_bytes = sample_rate * 2

    while not rospy.is_shutdown():
        try:
            LOGGER.info("Connecting to audio stream: %s", audio_url)
            with requests.get(audio_url, stream=True, timeout=(3.0, None)) as resp:
                resp.raise_for_status()
                LOGGER.info("Audio stream connected: %s", audio_url)
                for data in resp.iter_content(chunk_size=chunk_size):
                    if rospy.is_shutdown():
                        break
                    if not data:
                        continue
                    audio_buffer.extend(data)
                    if len(audio_buffer) >= log_interval_bytes:
                        LOGGER.debug("Audio buffer: %d bytes (%.1fs @ %dHz)",
                                     len(audio_buffer),
                                     len(audio_buffer) / (sample_rate * 2),
                                     sample_rate)
                        audio_buffer.clear()
        except requests.RequestException as exc:
            LOGGER.warning("Audio stream reconnect after error: %s", exc)
            time.sleep(reconnect_delay)
        except Exception as exc:
            LOGGER.warning("Audio stream error: %s", exc)
            time.sleep(reconnect_delay)


# ---------------------------------------------------------------------------
#  Main
# ---------------------------------------------------------------------------
def main():
    args = parse_args()
    configure_logging(args.verbose)

    head_size = tuple(int(x) for x in args.head_size.split(","))
    down_size = tuple(int(x) for x in args.down_size.split(","))
    public_host = args.public_host or args.host

    # Build dispatcher
    dispatcher = Dispatcher(
        a2_endpoint=args.a2_endpoint,
        a4_endpoint=args.a4_endpoint,
        a2_scp_target=args.a2_scp_target,
        a2_json_path=args.a2_json_path,
        a4_scp_target=args.a4_scp_target,
        a4_json_path=args.a4_json_path,
        a4_text_endpoint=args.a4_text_endpoint,
        a4_api_key=args.a4_api_key,
        timeout=args.post_timeout,
    )

    # Start MJPEG HTTP servers (one port per stream)
    head_server = MjpegStreamServer(
        host=args.host,
        port=args.head_port,
        stream_name="head",
        target_fps=args.target_fps,
    )
    head_server.start()

    down_server = MjpegStreamServer(
        host=args.host,
        port=args.down_port,
        stream_name="down",
        target_fps=args.target_fps,
    )
    down_server.start()
    rgbd_server = None

    # Initialize ROS node
    rospy.init_node("dual_mjpeg_stream_sender", anonymous=False)

    head_source = args.head_topic or args.head_device or "(未配置)"
    down_source = args.down_topic or args.down_device or "(未配置)"
    rgbd_source = "未启用"

    if args.enable_rgbd:
        rgbd_server = RgbdStreamServer(
            host=args.host,
            port=args.rgbd_port,
            target_fps=args.target_fps,
        )
        rgbd_server.start()
        rgbd_thread = threading.Thread(
            target=realsense_rgbd_capture_loop,
            args=(args,),
            daemon=True,
        )
        rgbd_thread.start()
        rgbd_source = (
            f"RealSense serial={args.rgbd_serial or '(auto)'} "
            f"color_label={args.rgbd_color_device} "
            f"({args.rgbd_width}x{args.rgbd_height}@{args.rgbd_fps})"
        )

    # Subscribe head camera: ROS topic overrides v4l2 device
    if args.head_topic:
        head_cb = make_image_callback("head", head_size, args.jpeg_quality)
        rospy.Subscriber(args.head_topic, Image, head_cb,
                         queue_size=1, buff_size=2**24)
        LOGGER.info("Head camera using ROS topic: %s", args.head_topic)
    elif args.head_device:
        # Test if device is available before starting thread
        dev_idx = _device_to_index(args.head_device)
        test_cap = cv2.VideoCapture(dev_idx, cv2.CAP_V4L2)
        if test_cap.isOpened():
            test_cap.release()
            head_thread = threading.Thread(
                target=v4l2_capture_loop,
                args=(args.head_device, "head", head_size,
                      args.jpeg_quality, args.target_fps),
                daemon=True,
            )
            head_thread.start()
            LOGGER.info("Head camera V4L2 thread started: %s", args.head_device)
        else:
            test_cap.release()
            LOGGER.warning("Head device %s busy/failed, trying ROS topic fallback: /d455/color/image_raw",
                           args.head_device)
            head_cb = make_image_callback("head", head_size, args.jpeg_quality)
            rospy.Subscriber("/d455/color/image_raw", Image, head_cb,
                             queue_size=1, buff_size=2**24)
            head_source = "/d455/color/image_raw (fallback)"

    # Subscribe down camera: ROS topic overrides v4l2 device
    if args.down_topic:
        down_cb = make_image_callback("down", down_size, args.jpeg_quality)
        rospy.Subscriber(args.down_topic, Image, down_cb,
                         queue_size=1, buff_size=2**24)
        LOGGER.info("Down camera using ROS topic: %s", args.down_topic)
    elif args.down_device:
        dev_idx = _device_to_index(args.down_device)
        test_cap = cv2.VideoCapture(dev_idx, cv2.CAP_V4L2)
        if test_cap.isOpened():
            test_cap.release()
            down_thread = threading.Thread(
                target=v4l2_capture_loop,
                args=(args.down_device, "down", down_size,
                      args.jpeg_quality, args.target_fps),
                daemon=True,
            )
            down_thread.start()
            LOGGER.info("Down camera V4L2 thread started: %s", args.down_device)
        else:
            test_cap.release()
            LOGGER.warning("Down device %s busy/failed, trying ROS topic fallback: /down_camera/image_raw",
                           args.down_device)
            down_cb = make_image_callback("down", down_size, args.jpeg_quality)
            rospy.Subscriber("/down_camera/image_raw", Image, down_cb,
                             queue_size=1, buff_size=2**24)
            down_source = "/down_camera/image_raw (fallback)"

    # Print URLs
    head_base = f"http://{public_host}:{args.head_port}"
    down_base = f"http://{public_host}:{args.down_port}"
    rgbd_base = f"http://{public_host}:{args.rgbd_port}"
    rgbd_text = ""
    if args.enable_rgbd:
        rgbd_text = (
            f"  --- RGB-D RealSense (port {args.rgbd_port}) ---\n"
            f"  首页:      {rgbd_base}/\n"
            f"  彩色流:    {rgbd_base}/color.mjpg\n"
            f"  深度流:    {rgbd_base}/depth.mjpg\n"
            f"  彩色快照:  {rgbd_base}/color.jpg\n"
            f"  深度快照:  {rgbd_base}/depth.jpg\n"
            f"  原始深度:  {rgbd_base}/depth_raw.png\n"
            f"  RGBD数据:  {rgbd_base}/rgbd.npz\n"
            f"  参数信息:  {rgbd_base}/info.json\n"
        )
    print(
        f"\n============================================================\n"
        f"  机器人双路视频流 HTTP 服务已启动\n"
        f"  --- 头部相机 (port {args.head_port}) ---\n"
        f"  首页:      {head_base}/\n"
        f"  实时流:    {head_base}/video.mjpg\n"
        f"  快照:      {head_base}/video.jpg\n"
        f"  --- 下方相机 (port {args.down_port}) ---\n"
        f"  首页:      {down_base}/\n"
        f"  实时流:    {down_base}/video.mjpg\n"
        f"  快照:      {down_base}/video.jpg\n"
        f"{rgbd_text}"
        f"  --- 来源 ---\n"
        f"  头部:      {head_source}  ({head_size[0]}x{head_size[1]})\n"
        f"  下方:      {down_source}  ({down_size[0]}x{down_size[1]})\n"
        f"  RGB-D:     {rgbd_source}\n"
        f"  帧率: {args.target_fps} FPS\n"
        f"============================================================",
        flush=True
    )

    # Start audio HTTP streaming thread (if configured)
    if args.audio_stream_url:
        audio_thread = threading.Thread(
            target=audio_stream_loop,
            args=(args.audio_stream_url, args.sample_rate,
                  args.audio_chunk_size, args.audio_reconnect_delay,
                  dispatcher),
            daemon=True,
        )
        audio_thread.start()
        LOGGER.info("Audio streaming thread started: %s", args.audio_stream_url)

    rospy.spin()
    head_server.stop()
    down_server.stop()
    if rgbd_server is not None:
        rgbd_server.stop()


if __name__ == "__main__":
    main()
