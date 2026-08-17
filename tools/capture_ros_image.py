#!/usr/bin/env python3
"""Capture one public ROS image without leaving a subscriber running."""

import argparse
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("topic")
    parser.add_argument("output")
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()
    if args.timeout <= 0.0:
        parser.error("--timeout must be positive")

    rclpy.init()
    node = Node("single_image_capture")
    bridge = CvBridge()
    captured = False

    def callback(message):
        nonlocal captured
        image = bridge.imgmsg_to_cv2(message, "bgr8")
        if not cv2.imwrite(args.output, image):
            raise RuntimeError(f"failed to write {args.output}")
        captured = True

    subscription = node.create_subscription(Image, args.topic, callback, 1)
    deadline = time.monotonic() + args.timeout
    try:
        while not captured and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
    if not captured:
        raise TimeoutError(f"no image received on {args.topic}")


if __name__ == "__main__":
    main()
