#!/usr/bin/env python3
"""Compatibility entry point for the RGB-D-only stream.

The RGB-D implementation now lives in stream_sender.py so the dual video,
audio dispatch, and RealSense depth endpoints share one code path. This wrapper
keeps the previous rgbd_stream_sender.py command usable for RGB-D-only testing.
"""

from __future__ import annotations

import argparse
import logging
import threading

import rospy

from stream_sender import (
    DEFAULT_REALSENSE_SERIAL,
    RgbdStreamServer,
    configure_logging,
    realsense_rgbd_capture_loop,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Serve aligned RealSense RGB-D over HTTP/MJPEG.")
    parser.add_argument("--host", default="0.0.0.0", help="HTTP bind host.")
    parser.add_argument("--port", type=int, default=18082, help="HTTP port for RGB-D endpoints.")
    parser.add_argument("--public-host", default=None, help="Host printed in URLs. Defaults to --host.")
    parser.add_argument(
        "--serial",
        default=DEFAULT_REALSENSE_SERIAL,
        help="RealSense serial number. Empty string lets librealsense choose the device.",
    )
    parser.add_argument(
        "--color-device",
        default="/dev/video10",
        help="Operator label for the color node associated with this RGB-D camera.",
    )
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30, help="RealSense capture FPS.")
    parser.add_argument("--target-fps", type=int, default=15, help="HTTP MJPEG output FPS.")
    parser.add_argument("--jpeg-quality", type=int, default=80)
    parser.add_argument("--depth-min", type=float, default=0.05, help="Minimum depth in meters for preview.")
    parser.add_argument("--depth-max", type=float, default=2.0, help="Maximum depth in meters for preview.")
    parser.add_argument("-v", "--verbose", action="store_true")
    return parser.parse_args()


def rgbd_only_args(args: argparse.Namespace) -> argparse.Namespace:
    return argparse.Namespace(
        rgbd_serial=args.serial,
        rgbd_color_device=args.color_device,
        rgbd_width=args.width,
        rgbd_height=args.height,
        rgbd_fps=args.fps,
        rgbd_depth_min=args.depth_min,
        rgbd_depth_max=args.depth_max,
        target_fps=args.target_fps,
        jpeg_quality=args.jpeg_quality,
    )


def main() -> int:
    args = parse_args()
    configure_logging(args.verbose)
    rospy.init_node("rgbd_mjpeg_stream_sender", anonymous=False)

    server = RgbdStreamServer(args.host, args.port, args.target_fps)
    server.start()
    capture_thread = threading.Thread(
        target=realsense_rgbd_capture_loop,
        args=(rgbd_only_args(args),),
        daemon=True,
    )
    capture_thread.start()

    public_host = args.public_host or args.host
    base_url = f"http://{public_host}:{args.port}"
    print(
        f"\n============================================================\n"
        f"  RGB-D HTTP service started\n"
        f"  Index:          {base_url}/\n"
        f"  Color stream:   {base_url}/color.mjpg\n"
        f"  Depth stream:   {base_url}/depth.mjpg\n"
        f"  Color snapshot: {base_url}/color.jpg\n"
        f"  Depth preview:  {base_url}/depth.jpg\n"
        f"  Raw depth PNG:  {base_url}/depth_raw.png\n"
        f"  RGB-D NPZ:      {base_url}/rgbd.npz\n"
        f"  Info JSON:      {base_url}/info.json\n"
        f"  Source label:   {args.color_device}\n"
        f"============================================================",
        flush=True,
    )

    try:
        rospy.spin()
    finally:
        server.stop()
        capture_thread.join(timeout=2.0)
        logging.getLogger(__name__).info("RGB-D-only stream stopped")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
