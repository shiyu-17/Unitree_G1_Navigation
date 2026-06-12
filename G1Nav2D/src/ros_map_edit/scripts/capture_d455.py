#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import datetime as dt
import os
import sys

import cv2


def build_parser():
    parser = argparse.ArgumentParser(description="Capture one color image from RealSense D455.")
    parser.add_argument(
        "--device",
        default="/dev/video10",
        help="D455 color V4L2 device. Default: /dev/video10",
    )
    parser.add_argument(
        "--output-dir",
        default="camera_captures",
        help="Directory for captured JPEG files.",
    )
    parser.add_argument("--width", type=int, default=640, help="Requested capture width.")
    parser.add_argument("--height", type=int, default=480, help="Requested capture height.")
    parser.add_argument("--fps", type=int, default=30, help="Requested capture FPS.")
    parser.add_argument(
        "--warmup-frames",
        type=int,
        default=10,
        help="Frames to discard before saving.",
    )
    return parser


def configure_capture(cap, width, height, fps):
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)


def read_stable_frame(cap, warmup_frames):
    frame = None
    for _ in range(max(1, warmup_frames + 1)):
        ok, candidate = cap.read()
        if ok and candidate is not None:
            frame = candidate
    return frame


def capture_d455(args):
    if not os.path.exists(args.device):
        raise RuntimeError(f"{args.device} does not exist")

    cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"failed to open {args.device}")

    try:
        configure_capture(cap, args.width, args.height, args.fps)
        frame = read_stable_frame(cap, args.warmup_frames)
    finally:
        cap.release()

    if frame is None:
        raise RuntimeError(f"failed to read a frame from {args.device}")

    if len(frame.shape) == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

    os.makedirs(args.output_dir, exist_ok=True)
    timestamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output_path = os.path.join(args.output_dir, f"{timestamp}_d455.jpg")
    if not cv2.imwrite(output_path, frame):
        raise RuntimeError(f"failed to write {output_path}")

    return frame, output_path


def main():
    args = build_parser().parse_args()
    try:
        frame, output_path = capture_d455(args)
    except Exception as exc:
        print(f"D455 capture failed: {exc}", file=sys.stderr)
        return 1

    print(f"D455: device={args.device}, frame.shape={frame.shape}, saved={output_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
