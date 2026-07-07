#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Publish a one-shot grasp-complete ROS signal.

Call this script after the arm has lowered and returned to the reset pose.
"""

import argparse
import sys
import time

try:
    import rospy
    from std_msgs.msg import Empty
except Exception as exc:
    print(f"[ERROR] ROS imports failed: {exc}", file=sys.stderr)
    print("Please source the ROS environment before running this script.", file=sys.stderr)
    sys.exit(1)


def publish_once(topic: str, delay: float, wait_timeout: float) -> int:
    rospy.init_node("publish_grasp_complete", anonymous=True)
    pub = rospy.Publisher(topic, Empty, queue_size=1)

    start = time.time()
    rate = rospy.Rate(20)
    while (
        not rospy.is_shutdown()
        and pub.get_num_connections() == 0
        and (time.time() - start) < wait_timeout
    ):
        rate.sleep()

    if delay > 0:
        rospy.sleep(delay)

    pub.publish(Empty())
    rospy.loginfo("Published grasp-complete signal on %s", topic)
    print(f"Published grasp-complete signal on {topic}", flush=True)
    rospy.sleep(0.2)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Publish a one-shot grasp-complete ROS signal.")
    parser.add_argument("--topic", default="/signal_5", help="ROS topic consumed by task_state_machine.py")
    parser.add_argument("--delay", type=float, default=0.0, help="Delay in seconds before publishing")
    parser.add_argument(
        "--wait-timeout",
        type=float,
        default=2.0,
        help="Seconds to wait for a subscriber before publishing anyway",
    )
    args = parser.parse_args()
    return publish_once(args.topic, args.delay, args.wait_timeout)


if __name__ == "__main__":
    sys.exit(main())