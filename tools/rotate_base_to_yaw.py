#!/usr/bin/env python3
"""Rotate in place through the BaseCommandSupervisor to a public odom yaw."""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.spatial.transform import Rotation


def wrap_to_pi(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def directed_yaw_error(target, measured, direction="shortest"):
    """Return a signed yaw error while preserving an explicitly safe turn side."""

    shortest = wrap_to_pi(target - measured)
    if direction == "shortest" or abs(shortest) <= 1e-12:
        return shortest
    if direction == "left":
        return (target - measured) % (2.0 * math.pi)
    if direction == "right":
        return -((measured - target) % (2.0 * math.pi))
    raise ValueError(f"unsupported turn direction: {direction}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("yaw", type=float)
    parser.add_argument("--timeout", type=float, default=20.0)
    parser.add_argument(
        "--direction",
        choices=("shortest", "left", "right"),
        default="shortest",
        help="turn side to request from the unchanged LaserScan supervisor",
    )
    args = parser.parse_args()
    if not math.isfinite(args.yaw) or args.timeout <= 0.0:
        parser.error("yaw must be finite and timeout must be positive")

    rclpy.init()
    node = Node("public_odom_yaw_calibration")
    publisher = node.create_publisher(Twist, "/baseline/cmd_vel_desired", 5)
    measured_yaw = None

    def odom_cb(message):
        nonlocal measured_yaw
        q = message.pose.pose.orientation
        measured_yaw = float(
            Rotation.from_quat((q.x, q.y, q.z, q.w)).as_euler("xyz")[2]
        )

    subscription = node.create_subscription(
        Odometry, "/slamware_ros_sdk_server_node/odom", odom_cb, 10
    )
    deadline = time.monotonic() + args.timeout
    stable = 0
    success = False
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=1.0 / 30.0)
            command = Twist()
            if measured_yaw is not None:
                shortest_error = wrap_to_pi(args.yaw - measured_yaw)
                error = directed_yaw_error(
                    args.yaw, measured_yaw, direction=args.direction
                )
                if abs(shortest_error) <= 0.025:
                    stable += 1
                else:
                    stable = 0
                    command.angular.z = max(-0.45, min(0.45, 1.5 * error))
                if stable >= 5:
                    success = True
            publisher.publish(command)
            if success:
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
        raise TimeoutError("failed to reach requested yaw through Supervisor")


if __name__ == "__main__":
    main()
