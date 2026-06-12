#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import json
import os
import select
import sys
import termios
import time
import tty

import cv2
import numpy as np
import pyrealsense2 as rs


TUM_DEPTH_FACTOR = 5000.0
DEFAULT_WIDTH = 640
DEFAULT_HEIGHT = 480
DEFAULT_FPS = 30


def build_parser():
    parser = argparse.ArgumentParser(
        description="Capture aligned RealSense D455 RGB-D pairs in TUM RGB-D format."
    )
    parser.add_argument(
        "--output-dir",
        default="d455_tum_rgbd",
        help="Output dataset directory. Default: d455_tum_rgbd",
    )
    parser.add_argument(
        "--serial",
        default=None,
        help="D455 serial number. If omitted, the first D455 is used.",
    )
    parser.add_argument(
        "--count",
        type=int,
        default=1,
        help="Number of RGB-D pairs to save. Ignored with --until-q. Default: 1",
    )
    parser.add_argument(
        "--until-q",
        action="store_true",
        help="Keep saving RGB-D pairs until q is pressed in the terminal.",
    )
    parser.add_argument(
        "--warmup-frames",
        type=int,
        default=30,
        help="Frames to discard before saving. Default: 30",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=DEFAULT_WIDTH,
        help=f"Capture width. Default: {DEFAULT_WIDTH}",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=DEFAULT_HEIGHT,
        help=f"Capture height. Default: {DEFAULT_HEIGHT}",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=DEFAULT_FPS,
        help=f"Capture FPS. Default: {DEFAULT_FPS}",
    )
    parser.add_argument(
        "--timeout-ms",
        type=int,
        default=5000,
        help="RealSense frame wait timeout in milliseconds. Default: 5000",
    )
    parser.add_argument(
        "--timestamp-source",
        choices=("system", "device"),
        default="system",
        help="Timestamp source for TUM files. Default: system",
    )
    parser.add_argument(
        "--no-save",
        action="store_true",
        help="Disable dataset saving (RGB/Depth png and txt files).",
    )
    parser.add_argument(
        "--ros-publish",
        action="store_true",
        help="Publish aligned RGB-D to ROS topics for real-time visualization.",
    )
    parser.add_argument(
        "--color-topic",
        default="/d455/color/image_raw",
        help="ROS topic for aligned color image. Default: /d455/color/image_raw",
    )
    parser.add_argument(
        "--depth-topic",
        default="/d455/aligned_depth_to_color/image_raw",
        help="ROS topic for aligned depth image (16UC1). Default: /d455/aligned_depth_to_color/image_raw",
    )
    parser.add_argument(
        "--camera-info-topic",
        default="/d455/color/camera_info",
        help="ROS topic for color camera info. Default: /d455/color/camera_info",
    )
    parser.add_argument(
        "--frame-id",
        default="d455_color_optical_frame",
        help="ROS frame_id used by published images. Default: d455_color_optical_frame",
    )
    parser.add_argument(
        "--show-window",
        action="store_true",
        help="Show local OpenCV preview window (press q to quit).",
    )
    return parser


class TerminalQuitWatcher:
    def __init__(self, enabled):
        self.enabled = enabled and sys.stdin.isatty()
        self.fd = None
        self.old_settings = None

    def __enter__(self):
        if self.enabled:
            self.fd = sys.stdin.fileno()
            self.old_settings = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        return self

    def __exit__(self, exc_type, exc, tb):
        if self.enabled and self.old_settings is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)

    def pressed_q(self):
        if not self.enabled:
            return False

        ready, _, _ = select.select([sys.stdin], [], [], 0)
        if not ready:
            return False

        key = sys.stdin.read(1)
        return key.lower() == "q"


def get_device_info(device):
    return {
        "name": device.get_info(rs.camera_info.name),
        "serial": device.get_info(rs.camera_info.serial_number),
    }


def find_d455(serial=None):
    ctx = rs.context()
    devices = list(ctx.query_devices())
    if not devices:
        raise RuntimeError("no RealSense devices found")

    for device in devices:
        info = get_device_info(device)
        if serial and info["serial"] != serial:
            continue
        if "D455" in info["name"]:
            return device, info

    if serial:
        raise RuntimeError(f"D455 with serial {serial} was not found")
    raise RuntimeError("no D455 device found")


def collect_video_profiles(device):
    depth_profiles = set()
    color_profiles = set()

    for sensor in device.query_sensors():
        for profile in sensor.get_stream_profiles():
            if not profile.is_video_stream_profile():
                continue

            video_profile = profile.as_video_stream_profile()
            key = (video_profile.width(), video_profile.height(), profile.fps())
            if profile.stream_type() == rs.stream.depth and profile.format() == rs.format.z16:
                depth_profiles.add(key)
            elif profile.stream_type() == rs.stream.color and profile.format() == rs.format.bgr8:
                color_profiles.add(key)

    return depth_profiles, color_profiles


def choose_profile(device, width=None, height=None, fps=None):
    depth_profiles, color_profiles = collect_video_profiles(device)
    common_profiles = depth_profiles & color_profiles
    if not common_profiles:
        raise RuntimeError("no common D455 color/depth profiles found")

    if width is not None or height is not None or fps is not None:
        if width is None or height is None or fps is None:
            raise RuntimeError("--width, --height and --fps must be set together")

        requested = (width, height, fps)
        if requested not in common_profiles:
            available = ", ".join(
                f"{w}x{h}@{f}" for w, h, f in sorted(common_profiles, reverse=True)
            )
            raise RuntimeError(
                f"requested profile {width}x{height}@{fps} is not common to RGB/depth. "
                f"Available common profiles: {available}"
            )
        return requested

    return max(common_profiles, key=lambda item: (item[0] * item[1], item[2]))


def ensure_tum_layout(output_dir):
    rgb_dir = os.path.join(output_dir, "rgb")
    depth_dir = os.path.join(output_dir, "depth")
    os.makedirs(rgb_dir, exist_ok=True)
    os.makedirs(depth_dir, exist_ok=True)
    return rgb_dir, depth_dir


def ensure_tum_index(path, header_lines):
    if os.path.exists(path) and os.path.getsize(path) > 0:
        return

    with open(path, "w", encoding="utf-8") as f:
        for line in header_lines:
            f.write(f"# {line}\n")


def append_tum_entry(path, line):
    with open(path, "a", encoding="utf-8") as f:
        f.write(f"{line}\n")


def frame_timestamp(frames, source):
    if source == "device":
        return frames.get_timestamp() / 1000.0
    return time.time()


def create_image_msg(image, encoding, stamp, frame_id):
    from sensor_msgs.msg import Image

    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = image.shape[0]
    msg.width = image.shape[1]
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = int(image.strides[0])
    msg.data = image.tobytes()
    return msg


def create_camera_info_msg(stamp, frame_id, intrinsics):
    from sensor_msgs.msg import CameraInfo

    msg = CameraInfo()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.width = intrinsics.width
    msg.height = intrinsics.height
    msg.distortion_model = str(intrinsics.model)
    msg.D = list(intrinsics.coeffs)
    msg.K = [
        intrinsics.fx,
        0.0,
        intrinsics.ppx,
        0.0,
        intrinsics.fy,
        intrinsics.ppy,
        0.0,
        0.0,
        1.0,
    ]
    msg.R = [
        1.0,
        0.0,
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ]
    msg.P = [
        intrinsics.fx,
        0.0,
        intrinsics.ppx,
        0.0,
        0.0,
        intrinsics.fy,
        intrinsics.ppy,
        0.0,
        0.0,
        0.0,
        1.0,
        0.0,
    ]
    return msg


def depth_preview(depth_tum):
    clipped = np.clip(depth_tum, 0, 5000).astype(np.uint16)
    depth_u8 = cv2.convertScaleAbs(clipped, alpha=255.0 / 5000.0)
    return cv2.applyColorMap(depth_u8, cv2.COLORMAP_JET)


def save_metadata(output_dir, device_info, width, height, fps, depth_scale, profile):
    color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
    intrinsics = color_profile.get_intrinsics()
    metadata = {
        "device": device_info,
        "profile": {
            "width": width,
            "height": height,
            "fps": fps,
            "color_format": "bgr8",
            "depth_format": "z16",
            "alignment": "depth_to_color",
        },
        "tum_depth_factor": TUM_DEPTH_FACTOR,
        "realsense_depth_scale_meters_per_unit": depth_scale,
        "aligned_depth_meters": "depth_png_value / tum_depth_factor",
        "color_intrinsics_for_aligned_depth": {
            "width": intrinsics.width,
            "height": intrinsics.height,
            "fx": intrinsics.fx,
            "fy": intrinsics.fy,
            "ppx": intrinsics.ppx,
            "ppy": intrinsics.ppy,
            "model": str(intrinsics.model),
            "coeffs": list(intrinsics.coeffs),
        },
    }

    metadata_path = os.path.join(output_dir, "metadata.json")
    with open(metadata_path, "w", encoding="utf-8") as f:
        json.dump(metadata, f, indent=2, ensure_ascii=False)


def convert_depth_to_tum(depth_image, depth_scale):
    depth_meters = depth_image.astype(np.float32) * depth_scale
    depth_tum = np.rint(depth_meters * TUM_DEPTH_FACTOR)
    return np.clip(depth_tum, 0, np.iinfo(np.uint16).max).astype(np.uint16)


def capture_dataset(args):
    device, device_info = find_d455(args.serial)
    width, height, fps = choose_profile(device, args.width, args.height, args.fps)
    save_enabled = not args.no_save

    if save_enabled:
        rgb_dir, depth_dir = ensure_tum_layout(args.output_dir)
    else:
        rgb_dir, depth_dir = None, None

    if save_enabled:
        rgb_txt = os.path.join(args.output_dir, "rgb.txt")
        depth_txt = os.path.join(args.output_dir, "depth.txt")
        associations_txt = os.path.join(args.output_dir, "associations.txt")
        ensure_tum_index(rgb_txt, ["timestamp filename", "color images"])
        ensure_tum_index(depth_txt, ["timestamp filename", "depth images in TUM format"])
        ensure_tum_index(
            associations_txt,
            ["rgb_timestamp rgb_filename depth_timestamp depth_filename"],
        )
    else:
        rgb_txt = depth_txt = associations_txt = None

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(device_info["serial"])
    config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)

    align = rs.align(rs.stream.color)
    profile = pipeline.start(config)
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()
    if save_enabled:
        save_metadata(args.output_dir, device_info, width, height, fps, depth_scale, profile)

    color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
    intrinsics = color_profile.get_intrinsics()

    rospy = None
    color_pub = None
    depth_pub = None
    camera_info_pub = None
    if args.ros_publish:
        import rospy as _rospy
        from sensor_msgs.msg import CameraInfo, Image  # noqa: F401

        rospy = _rospy
        if not rospy.core.is_initialized():
            rospy.init_node("d455_rgbd_capture", anonymous=True, disable_signals=True)
        color_pub = rospy.Publisher(args.color_topic, Image, queue_size=1)
        depth_pub = rospy.Publisher(args.depth_topic, Image, queue_size=1)
        camera_info_pub = rospy.Publisher(args.camera_info_topic, CameraInfo, queue_size=1)
        print(
            "ROS publishing enabled:\n"
            f"  color: {args.color_topic}\n"
            f"  depth: {args.depth_topic}\n"
            f"  camera_info: {args.camera_info_topic}\n"
            f"  frame_id: {args.frame_id}"
        )

    print(
        "D455: serial={serial}, profile={width}x{height}@{fps}, "
        "alignment=depth_to_color, depth_factor={factor}".format(
            serial=device_info["serial"],
            width=width,
            height=height,
            fps=fps,
            factor=TUM_DEPTH_FACTOR,
        )
    )

    saved = 0
    try:
        for _ in range(args.warmup_frames):
            frames = pipeline.wait_for_frames(args.timeout_ms)
            align.process(frames)

        if args.until_q:
            print("recording continuously; press q in this terminal to stop")

        with TerminalQuitWatcher(args.until_q) as quit_watcher:
            while args.until_q or saved < args.count:
                if quit_watcher.pressed_q():
                    print("q pressed, stopping capture")
                    break

                frames = pipeline.wait_for_frames(args.timeout_ms)
                timestamp = frame_timestamp(frames, args.timestamp_source)
                aligned_frames = align.process(frames)
                color_frame = aligned_frames.get_color_frame()
                depth_frame = aligned_frames.get_depth_frame()
                if not color_frame or not depth_frame:
                    continue

                color_image = np.asanyarray(color_frame.get_data())
                depth_image = np.asanyarray(depth_frame.get_data())
                if color_image.shape[:2] != depth_image.shape[:2]:
                    raise RuntimeError(
                        f"alignment failed: color shape={color_image.shape}, "
                        f"depth shape={depth_image.shape}"
                    )

                depth_tum = convert_depth_to_tum(depth_image, depth_scale)
                stamp = f"{timestamp:.6f}"

                if args.ros_publish and rospy is not None:
                    ros_stamp = rospy.Time.from_sec(timestamp)
                    color_msg = create_image_msg(color_image, "bgr8", ros_stamp, args.frame_id)
                    depth_msg = create_image_msg(depth_tum, "16UC1", ros_stamp, args.frame_id)
                    cam_info_msg = create_camera_info_msg(ros_stamp, args.frame_id, intrinsics)
                    color_pub.publish(color_msg)
                    depth_pub.publish(depth_msg)
                    camera_info_pub.publish(cam_info_msg)

                if args.show_window:
                    vis = np.hstack((color_image, depth_preview(depth_tum)))
                    cv2.imshow("D455 RGB-D Preview", vis)
                    if (cv2.waitKey(1) & 0xFF) == ord("q"):
                        print("q pressed in preview window, stopping capture")
                        break

                if save_enabled:
                    rgb_rel = f"rgb/{stamp}.png"
                    depth_rel = f"depth/{stamp}.png"
                    rgb_path = os.path.join(args.output_dir, rgb_rel)
                    depth_path = os.path.join(args.output_dir, depth_rel)

                    if not cv2.imwrite(rgb_path, color_image):
                        raise RuntimeError(f"failed to write {rgb_path}")
                    if not cv2.imwrite(depth_path, depth_tum):
                        raise RuntimeError(f"failed to write {depth_path}")

                    append_tum_entry(rgb_txt, f"{stamp} {rgb_rel}")
                    append_tum_entry(depth_txt, f"{stamp} {depth_rel}")
                    append_tum_entry(associations_txt, f"{stamp} {rgb_rel} {stamp} {depth_rel}")
                    saved += 1
                    total = "until q" if args.until_q else str(args.count)
                    print(
                        f"saved {saved}/{total}: {rgb_rel}, {depth_rel}, "
                        f"shape={color_image.shape[:2]}"
                    )
                else:
                    saved += 1
                    if not args.until_q:
                        total = str(args.count)
                        print(f"streamed {saved}/{total}: shape={color_image.shape[:2]}")
    finally:
        if args.show_window:
            cv2.destroyAllWindows()
        pipeline.stop()


def main():
    args = build_parser().parse_args()
    if args.no_save and not args.ros_publish and not args.show_window:
        print("--no-save requires --ros-publish and/or --show-window", file=sys.stderr)
        return 1
    if not args.until_q and args.count < 1:
        print("--count must be >= 1", file=sys.stderr)
        return 1

    try:
        capture_dataset(args)
    except Exception as exc:
        print(f"D455 TUM RGB-D capture failed: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
