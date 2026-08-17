#!/usr/bin/env python3
"""Capture a five-frame close RGB-D lock from a public R1.5 odom anchor."""

import argparse
import json
from pathlib import Path
import sys
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

from perception.anchored_rgbd_relock import (
    MultiFrameAnchoredRelock,
    anchored_depth_observation,
)
from perception.camera_transform_node import joint_position_map
from perception.camera_transform_provider import compute_from_joint_positions
from perception.rgbd_localization import CameraIntrinsics
from perception.target_selector import current_task_target


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def load_evidence(path):
    with path.open("r", encoding="utf-8") as stream:
        payload = json.load(stream)
    required = (
        "task_id",
        "kind",
        "P_odom_object",
        "P_camera_near",
        "bbox_xyxy",
        "sample_count",
    )
    if not isinstance(payload, dict) or any(key not in payload for key in required):
        raise ValueError("R1.5 evidence is incomplete")
    if payload["sample_count"] < 5 or not payload.get("valid", False):
        raise ValueError("R1.5 evidence is not a valid five-frame lock")
    values = np.asarray(
        (*payload["P_odom_object"], *payload["P_camera_near"], *payload["bbox_xyxy"]),
        dtype=float,
    )
    if not np.all(np.isfinite(values)) or payload["P_camera_near"][2] <= 0.0:
        raise ValueError("R1.5 evidence coordinates are invalid")
    return payload


class AnchoredRelockCapture(Node):
    def __init__(self, evidence, output_json, output_image):
        super().__init__("anchored_rgbd_relock_capture")
        self.evidence = evidence
        self.output_json = output_json
        self.output_image = output_image
        self.bridge = CvBridge()
        self.tracker = MultiFrameAnchoredRelock()
        self.intrinsics = None
        self.depth_message = None
        self.joint_transform = None
        self.joint_stamp = None
        self.t_odom_base = None
        self.odom_stamp = None
        self.base_still = False
        self.current_task = None
        self.latest_overlay = None
        self.failure_counts = {}
        self.done = False

        task_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            CameraInfo, "/head_camera/color/camera_info", self.camera_info_cb, 10
        )
        self.create_subscription(
            Image,
            "/head_camera/aligned_depth_to_color/image_raw",
            self.depth_cb,
            10,
        )
        self.create_subscription(Image, "/head_camera/color/image_raw", self.rgb_cb, 10)
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 10)
        self.create_subscription(
            Odometry, "/slamware_ros_sdk_server_node/odom", self.odom_cb, 10
        )
        self.create_subscription(
            String, "/supermarket_sorting/task", self.task_cb, task_qos
        )

    def camera_info_cb(self, message):
        try:
            self.intrinsics = CameraIntrinsics.from_camera_matrix(message.k)
        except ValueError:
            self.intrinsics = None

    def depth_cb(self, message):
        self.depth_message = message

    def joint_cb(self, message):
        try:
            self.joint_transform = compute_from_joint_positions(
                joint_position_map(message)
            )
            self.joint_stamp = stamp_seconds(message.header.stamp)
        except ValueError:
            self.joint_transform = None
            self.joint_stamp = None

    def odom_cb(self, message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        rotation = Rotation.from_quat((q.x, q.y, q.z, q.w))
        transform = np.eye(4)
        transform[:3, :3] = rotation.as_matrix()
        transform[:3, 3] = (p.x, p.y, p.z)
        self.t_odom_base = transform
        self.odom_stamp = stamp_seconds(message.header.stamp)
        twist = message.twist.twist
        linear = np.linalg.norm((twist.linear.x, twist.linear.y, twist.linear.z))
        angular = np.linalg.norm((twist.angular.x, twist.angular.y, twist.angular.z))
        self.base_still = linear <= 0.01 and angular <= 0.02

    def task_cb(self, message):
        try:
            self.current_task = current_task_target(message.data)
        except ValueError:
            self.current_task = None

    def reject(self, reason):
        self.failure_counts[reason] = self.failure_counts.get(reason, 0) + 1

    def rgb_cb(self, message):
        if self.done:
            return
        if (
            self.intrinsics is None
            or self.depth_message is None
            or self.joint_transform is None
            or self.t_odom_base is None
            or self.current_task is None
        ):
            self.reject("INPUT_NOT_READY")
            return
        if (
            self.current_task.task_id != self.evidence["task_id"]
            or self.current_task.kind != self.evidence["kind"]
        ):
            self.reject("TASK_MISMATCH")
            return
        if not self.base_still:
            self.reject("BASE_NOT_STILL")
            return
        rgb_stamp = stamp_seconds(message.header.stamp)
        depth_stamp = stamp_seconds(self.depth_message.header.stamp)
        if (
            abs(rgb_stamp - depth_stamp) > 0.15
            or abs(rgb_stamp - self.joint_stamp) > 0.15
            or abs(rgb_stamp - self.odom_stamp) > 0.20
        ):
            self.reject("SENSOR_TIMESTAMP_SKEW")
            return
        try:
            depth = self.bridge.imgmsg_to_cv2(self.depth_message)
            rgb = self.bridge.imgmsg_to_cv2(message, "bgr8")
        except Exception:
            self.reject("IMAGE_CONVERSION_FAILED")
            return

        observation = anchored_depth_observation(
            odom_anchor_xyz_m=self.evidence["P_odom_object"],
            t_odom_base=self.t_odom_base,
            t_base_camera=self.joint_transform,
            intrinsics=self.intrinsics,
            depth_image=depth,
            depth_encoding=self.depth_message.encoding,
            prior_bbox_xyxy=self.evidence["bbox_xyxy"],
            prior_camera_depth_m=self.evidence["P_camera_near"][2],
        )
        overlay = rgb.copy()
        if observation.roi_xyxy is not None:
            x1, y1, x2, y2 = observation.roi_xyxy
            color = (0, 255, 0) if observation.valid else (0, 0, 255)
            cv2.rectangle(overlay, (x1, y1), (x2, y2), color, 2)
        if observation.predicted_pixel_uv is not None:
            u, v = map(int, observation.predicted_pixel_uv)
            cv2.drawMarker(overlay, (u, v), (255, 0, 0), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(
            overlay,
            f"anchored relock: {observation.reason}",
            (15, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 255, 0) if observation.valid else (0, 0, 255),
            2,
        )
        self.latest_overlay = overlay
        if not observation.valid:
            self.reject(observation.reason)
            return
        self.tracker.observe(rgb_stamp, observation)
        if self.tracker.result is None:
            return

        result = self.tracker.result
        payload = {
            "state": "CLOSE_RANGE_ANCHORED_3D_LOCKED",
            "task_id": self.evidence["task_id"],
            "kind": self.evidence["kind"],
            "source_anchor": "R1_5_P_ODOM",
            "P_camera_close": result.camera_xyz_m,
            "P_base_close": result.base_xyz_m,
            "P_odom_close": result.odom_xyz_m,
            "sample_count": result.sample_count,
            "position_std_m": result.position_std_m,
            "max_jump_m": result.max_jump_m,
            "maximum_world_residual_m": result.maximum_world_residual_m,
            "rgb_stamp": rgb_stamp,
            "depth_stamp": depth_stamp,
            "joint_stamp": self.joint_stamp,
            "odom_stamp": self.odom_stamp,
            "base_stationary": True,
            "task_match": True,
            "prediction_only": False,
            "manipulation_allowed": True,
            "failure_counts": self.failure_counts,
        }
        with self.output_json.open("w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2, allow_nan=False)
            stream.write("\n")
        if not cv2.imwrite(str(self.output_image), self.latest_overlay):
            raise RuntimeError("failed to save relock overlay")
        self.done = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("output_json", type=Path)
    parser.add_argument("output_image", type=Path)
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args()
    if args.timeout <= 0.0:
        parser.error("timeout must be positive")
    evidence = load_evidence(args.evidence)

    rclpy.init()
    node = AnchoredRelockCapture(evidence, args.output_json, args.output_image)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not node.done:
        raise TimeoutError(f"anchored relock failed: {node.failure_counts}")


if __name__ == "__main__":
    main()
