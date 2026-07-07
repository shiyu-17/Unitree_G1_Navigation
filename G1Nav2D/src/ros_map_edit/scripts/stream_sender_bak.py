import asyncio
import threading
import time

import cv2
import numpy as np
import rospy
import websockets
from sensor_msgs.msg import Image

SERVER_B = "192.168.1.118"
PORT = 8001
API_KEY = "my-secret-key"

# 订阅导航脚本里 D455 实时发布的话题，不再直接打开 /dev/video*，避免抢占相机。
IMAGE_TOPIC = "/d455/color/image_raw"

TARGET_FPS = 15
JPEG_QUALITY = 80
OUTPUT_SIZE = (960, 720)

_latest_frame = None
_latest_stamp = None
_frame_lock = threading.Lock()


def image_msg_to_bgr(msg):
    if msg.encoding not in ("bgr8", "rgb8", "mono8", "bgra8", "rgba8"):
        raise ValueError(f"unsupported image encoding: {msg.encoding}")

    channels = {
        "mono8": 1,
        "bgr8": 3,
        "rgb8": 3,
        "bgra8": 4,
        "rgba8": 4,
    }[msg.encoding]
    dtype = np.uint8
    row = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step)
    image = row[:, : msg.width * channels]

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


def image_callback(msg):
    global _latest_frame, _latest_stamp
    try:
        frame = image_msg_to_bgr(msg)
    except Exception as exc:
        rospy.logwarn_throttle(2.0, "图像转换失败: %s", exc)
        return

    with _frame_lock:
        _latest_frame = frame
        _latest_stamp = msg.header.stamp.to_sec() if msg.header.stamp else time.time()


def get_latest_frame():
    with _frame_lock:
        if _latest_frame is None:
            return None, None
        return _latest_frame.copy(), _latest_stamp


async def send_video():
    uri = f"ws://{SERVER_B}:{PORT}/ws/video/robot?token={API_KEY}"

    async with websockets.connect(uri, max_size=None) as websocket:
        print("Connected to receiver.")
        print(f"Streaming ROS topic: {IMAGE_TOPIC}")

        frame_interval = 1.0 / TARGET_FPS
        last_sent_stamp = None

        while not rospy.is_shutdown():
            start_time = time.time()

            frame, stamp = get_latest_frame()
            if frame is None:
                await asyncio.sleep(0.1)
                continue
            if stamp == last_sent_stamp:
                await asyncio.sleep(0.01)
                continue
            last_sent_stamp = stamp

            # 可选：缩小分辨率，降低带宽
            frame = cv2.resize(frame, OUTPUT_SIZE)

            # 编码成 JPEG
            ok, buffer = cv2.imencode(
                ".jpg",
                frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
            )

            if not ok:
                print("Failed to encode frame.")
                continue

            # 发送二进制帧
            await websocket.send(buffer.tobytes())

            # 控制帧率
            elapsed = time.time() - start_time
            sleep_time = frame_interval - elapsed
            if sleep_time > 0:
                await asyncio.sleep(sleep_time)


if __name__ == "__main__":
    rospy.init_node("d455_ros_stream_sender", anonymous=False)
    rospy.Subscriber(IMAGE_TOPIC, Image, image_callback, queue_size=1, buff_size=2**24)
    asyncio.run(send_video())