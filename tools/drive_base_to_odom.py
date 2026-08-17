#!/usr/bin/env python3
"""Drive to one public odom pose through /baseline/cmd_vel_desired."""

import argparse
import math
from pathlib import Path
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.spatial.transform import Rotation

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

from common.odom_navigation import OdomGoal, OdomPoseController


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("x", type=float)
    parser.add_argument("y", type=float)
    parser.add_argument("yaw", type=float)
    parser.add_argument("--timeout", type=float, default=45.0)
    parser.add_argument("--max-linear", type=float, default=0.20)
    args = parser.parse_args()
    if not all(math.isfinite(value) for value in (args.x, args.y, args.yaw)):
        parser.error("goal must be finite")
    if args.timeout <= 0.0 or args.max_linear <= 0.0:
        parser.error("timeout and maximum speed must be positive")

    rclpy.init()
    node = Node("public_odom_pose_driver")
    publisher = node.create_publisher(Twist, "/baseline/cmd_vel_desired", 5)
    controller = OdomPoseController(max_linear_mps=args.max_linear)
    controller.set_goal(OdomGoal(args.x, args.y, args.yaw))
    pose = None

    def odom_cb(message):
        nonlocal pose
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = float(Rotation.from_quat((q.x, q.y, q.z, q.w)).as_euler("xyz")[2])
        pose = (float(p.x), float(p.y), yaw)

    subscription = node.create_subscription(
        Odometry, "/slamware_ros_sdk_server_node/odom", odom_cb, 10
    )
    deadline = time.monotonic() + args.timeout
    success = False
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=1.0 / 30.0)
            intent = controller.update(*pose) if pose is not None else controller.stop()
            command = Twist()
            command.linear.x = intent.linear_mps
            command.angular.z = intent.angular_rps
            publisher.publish(command)
            if intent.reached:
                success = True
                break
    finally:
        zero = Twist()
        for _ in range(10):
            publisher.publish(zero)
            rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
    if not success:
        raise TimeoutError("odom goal not reached through BaseCommandSupervisor")


if __name__ == "__main__":
    main()
