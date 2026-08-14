#!/usr/bin/env python3
"""Publish the MMK2 client-side base-to-camera transform from joint states."""

import argparse

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState

from perception.camera_transform_provider import (
    CameraTransformError,
    REQUIRED_JOINT_NAMES,
    compute_from_joint_positions,
)


JOINT_TOPIC = "/joint_states"
TRANSFORM_TOPIC = "/supermarket_sorting/camera_transform"
BASE_FRAME = "base_link"
CLIENT_CAMERA_FRAME = "head_camera_client_fk"


def joint_position_map(message: JointState):
    """Return a validated name-to-position map for the required joints."""

    if len(message.name) != len(message.position):
        raise CameraTransformError("joint name/position lengths differ")
    positions = {}
    for name, position in zip(message.name, message.position):
        if name in positions:
            raise CameraTransformError(f"duplicate joint name: {name}")
        positions[name] = float(position)
    missing = [name for name in REQUIRED_JOINT_NAMES if name not in positions]
    if missing:
        raise CameraTransformError(f"missing required joints: {', '.join(missing)}")
    return positions


def transform_message(matrix, stamp):
    """Convert ``p_base = matrix @ p_camera`` into TransformStamped."""

    transform = TransformStamped()
    transform.header.stamp = stamp
    transform.header.frame_id = BASE_FRAME
    transform.child_frame_id = CLIENT_CAMERA_FRAME
    translation = matrix[:3, 3]
    quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    transform.transform.translation.x = float(translation[0])
    transform.transform.translation.y = float(translation[1])
    transform.transform.translation.z = float(translation[2])
    transform.transform.rotation.x = float(quaternion[0])
    transform.transform.rotation.y = float(quaternion[1])
    transform.transform.rotation.z = float(quaternion[2])
    transform.transform.rotation.w = float(quaternion[3])
    return transform


class CameraTransformNode(Node):
    def __init__(self, publish_tf=False, log_interval=5.0):
        super().__init__("camera_transform_provider")
        self.publish_tf = bool(publish_tf)
        self.log_interval = float(log_interval)
        self.last_log_time = -np.inf
        self.valid_samples = 0
        self.invalid_samples = 0
        self.transform_pub = self.create_publisher(
            TransformStamped, TRANSFORM_TOPIC, 10
        )
        self.tf_broadcaster = None
        if self.publish_tf:
            from tf2_ros import TransformBroadcaster

            self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(JointState, JOINT_TOPIC, self.joint_cb, 10)
        self.get_logger().info(
            "camera transform source=CLIENT_FK "
            f"topic={TRANSFORM_TOPIC} publish_tf={self.publish_tf} "
            f"frames={BASE_FRAME}->{CLIENT_CAMERA_FRAME}"
        )

    def should_log(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_log_time < self.log_interval:
            return False
        self.last_log_time = now
        return True

    def joint_cb(self, message: JointState):
        try:
            positions = joint_position_map(message)
            matrix = compute_from_joint_positions(positions)
            output = transform_message(matrix, message.header.stamp)
        except (CameraTransformError, ValueError) as exc:
            self.invalid_samples += 1
            if self.should_log():
                self.get_logger().warning(
                    f"invalid public joint state: {exc}; transform not published"
                )
            return

        self.valid_samples += 1
        self.transform_pub.publish(output)
        if self.tf_broadcaster is not None:
            self.tf_broadcaster.sendTransform(output)
        if self.should_log():
            translation = matrix[:3, 3]
            self.get_logger().info(
                "CLIENT_FK valid "
                f"samples={self.valid_samples} invalid={self.invalid_samples} "
                f"translation=({translation[0]:.6f},"
                f"{translation[1]:.6f},{translation[2]:.6f})"
            )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--publish-tf",
        action="store_true",
        help=f"broadcast {BASE_FRAME} -> {CLIENT_CAMERA_FRAME} on /tf",
    )
    parser.add_argument("--log-interval", type=float, default=5.0)
    args = parser.parse_args()

    rclpy.init()
    node = CameraTransformNode(
        publish_tf=args.publish_tf, log_interval=args.log_interval
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
