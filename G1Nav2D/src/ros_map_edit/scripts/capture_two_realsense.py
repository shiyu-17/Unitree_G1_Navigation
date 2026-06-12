#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import datetime as dt
import os
import sys
from concurrent.futures import ThreadPoolExecutor, as_completed

import cv2


DEFAULT_CAMERAS = [
    ("realsense_435i", "/dev/video4"),
    ("realsense_455", "/dev/video10"),
]


def build_parser():
    parser = argparse.ArgumentParser(
        description="Capture one color image from each of the two RealSense cameras."
    )
    parser.add_argument(
        "--devices",
        nargs=2,
        default=[device for _, device in DEFAULT_CAMERAS],
        metavar=("CAM0", "CAM1"),
        help="Two V4L2 color devices. Default: /dev/video4 /dev/video10",
    )
    parser.add_argument(
        "--names",
        nargs=2,
        default=[name for name, _ in DEFAULT_CAMERAS],
        metavar=("NAME0", "NAME1"),
        help="Names used in output filenames.",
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
        if not ok or candidate is None:
            continue
        frame = candidate
    return frame


def capture_one(name, device, output_dir, width, height, fps, warmup_frames):
    if not os.path.exists(device):
        raise RuntimeError(f"{device} does not exist")

    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"failed to open {device}")

    try:
        configure_capture(cap, width, height, fps)
        frame = read_stable_frame(cap, warmup_frames)
    finally:
        cap.release()

    if frame is None:
        raise RuntimeError(f"failed to read a frame from {device}")

    if len(frame.shape) == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

    timestamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output_path = os.path.join(output_dir, f"{timestamp}_{name}.jpg")
    if not cv2.imwrite(output_path, frame):
        raise RuntimeError(f"failed to write {output_path}")

    return {
        "name": name,
        "device": device,
        "shape": frame.shape,
        "output_path": output_path,
    }


def main():
    args = build_parser().parse_args()
    os.makedirs(args.output_dir, exist_ok=True)

    cameras = list(zip(args.names, args.devices))
    results = []
    failures = []

    with ThreadPoolExecutor(max_workers=len(cameras)) as executor:
        future_to_camera = {
            executor.submit(
                capture_one,
                name,
                device,
                args.output_dir,
                args.width,
                args.height,
                args.fps,
                args.warmup_frames,
            ): (name, device)
            for name, device in cameras
        }

        for future in as_completed(future_to_camera):
            name, device = future_to_camera[future]
            try:
                results.append(future.result())
            except Exception as exc:
                failures.append((name, device, str(exc)))

    for result in sorted(results, key=lambda item: item["name"]):
        print(
            "{name}: device={device}, frame.shape={shape}, saved={output_path}".format(
                **result
            )
        )

    for name, device, error in failures:
        print(f"{name}: device={device}, error={error}", file=sys.stderr)

    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
