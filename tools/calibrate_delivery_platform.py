#!/usr/bin/env python3
"""Calibrate a delivery platform ROI using public RGB-D, odom, and joint topics.

The operator must identify the platform rectangle in a participant-visible RGB
frame with ``--roi x0,y0,x1,y1``.  No simulator object pose or Server file is
read.  Invalid/stale public state produces no calibration output.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
import yaml

from kinematics.mmk2_fk import MMK2FK


class DeliveryCalibrationNode(Node):
    def __init__(self, roi: tuple[int, int, int, int], *, required_frames: int, maximum_state_age_sec: float) -> None:
        super().__init__("m45_delivery_platform_calibrator")
        self.roi = roi
        self.required_frames = required_frames
        self.maximum_state_age_sec = maximum_state_age_sec
        self.bridge = CvBridge()
        self.fk = MMK2FK()
        self.camera_matrix = None
        self.distortion = None
        self.depth = None
        self.depth_stamp = None
        self.base_pos = None
        self.base_quat = None
        self.odom_stamp = None
        self.joint_stamp = None
        self.slide = 0.0
        self.head = [0.0, 0.0]
        self.samples: list[dict] = []
        self.last_rgb = None

        self.create_subscription(CameraInfo, "/head_camera/color/camera_info", self.camera_cb, 10)
        self.create_subscription(Image, "/head_camera/aligned_depth_to_color/image_raw", self.depth_cb, 10)
        self.create_subscription(Image, "/head_camera/color/image_raw", self.rgb_cb, 10)
        self.create_subscription(Odometry, "/slamware_ros_sdk_server_node/odom", self.odom_cb, 10)
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 10)

    @staticmethod
    def stamp_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    @property
    def complete(self) -> bool:
        return len(self.samples) >= self.required_frames

    def camera_cb(self, msg: CameraInfo) -> None:
        self.camera_matrix = np.asarray(msg.k, dtype=float).reshape(3, 3)
        self.distortion = list(map(float, msg.d))

    def depth_cb(self, msg: Image) -> None:
        self.depth = self.bridge.imgmsg_to_cv2(msg).astype(np.float64) * 1e-3
        self.depth_stamp = self.stamp_sec(msg.header.stamp)

    def odom_cb(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.base_pos = [p.x, p.y, p.z]
        self.base_quat = [q.w, q.x, q.y, q.z]
        self.odom_stamp = self.stamp_sec(msg.header.stamp)

    def joint_cb(self, msg: JointState) -> None:
        values = {name: msg.position[index] for index, name in enumerate(msg.name) if index < len(msg.position)}
        self.slide = values.get("slide_joint", self.slide)
        self.head = [values.get("head_yaw_joint", self.head[0]), values.get("head_pitch_joint", self.head[1])]
        self.joint_stamp = self.stamp_sec(msg.header.stamp)

    def camera_to_world(self) -> np.ndarray:
        self.fk.set_base_pose(self.base_pos, self.base_quat)
        self.fk.set_slide_joint(float(self.slide))
        self.fk.set_head_joints(list(map(float, self.head)))
        position, quaternion = self.fk.get_head_camera_pose()
        transform = np.eye(4)
        transform[:3, 3] = position
        transform[:3, :3] = Rotation.from_quat(quaternion[[1, 2, 3, 0]]).as_matrix()
        return transform

    def rgb_cb(self, msg: Image) -> None:
        if self.complete or self.camera_matrix is None or self.depth is None or self.base_pos is None or self.joint_stamp is None:
            return
        timestamp = self.stamp_sec(msg.header.stamp)
        state_stamps = (self.depth_stamp, self.odom_stamp, self.joint_stamp)
        if any(stamp is None or abs(timestamp - stamp) > self.maximum_state_age_sec for stamp in state_stamps):
            return
        rgb = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        x0, y0, x1, y1 = self.roi
        height, width = self.depth.shape
        if not (0 <= x0 < x1 < width and 0 <= y0 < y1 < height):
            raise ValueError("ROI is outside the public RGB-D frame")
        inset_x, inset_y = max(2, (x1 - x0) // 10), max(2, (y1 - y0) // 10)
        pixels = [
            (x0 + inset_x, y0 + inset_y),
            (x1 - inset_x, y0 + inset_y),
            (x0 + inset_x, y1 - inset_y),
            (x1 - inset_x, y1 - inset_y),
            ((x0 + x1) // 2, (y0 + y1) // 2),
        ]
        camera_points = [self.deproject(u, v) for u, v in pixels]
        if any(point is None for point in camera_points):
            return
        transform = self.camera_to_world()
        world_points = [(transform @ np.array([*point, 1.0]))[:3] for point in camera_points]
        self.samples.append({
            "timestamp": timestamp,
            "world_points": np.asarray(world_points),
            "camera_points": np.asarray(camera_points),
            "robot_position": list(map(float, self.base_pos)),
            "robot_quaternion_wxyz": list(map(float, self.base_quat)),
            "camera_to_world": transform,
        })
        self.last_rgb = rgb

    def deproject(self, u: int, v: int) -> np.ndarray | None:
        patch = self.depth[max(0, v - 3):v + 4, max(0, u - 3):u + 4]
        valid = patch[np.isfinite(patch) & (patch > 0.05) & (patch < 10.0)]
        if valid.size < 5:
            return None
        z = float(np.median(valid))
        fx, fy = self.camera_matrix[0, 0], self.camera_matrix[1, 1]
        cx, cy = self.camera_matrix[0, 2], self.camera_matrix[1, 2]
        return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])

    def result(self) -> dict:
        points = np.asarray([sample["world_points"] for sample in self.samples])
        median_points = np.median(points, axis=0)
        center = median_points[4]
        width = 0.5 * (np.linalg.norm(median_points[1] - median_points[0]) + np.linalg.norm(median_points[3] - median_points[2]))
        depth = 0.5 * (np.linalg.norm(median_points[2] - median_points[0]) + np.linalg.norm(median_points[3] - median_points[1]))
        x_axis = median_points[1] - median_points[0]
        yaw = float(np.arctan2(x_axis[1], x_axis[0]))
        center_spread = float(np.max(np.linalg.norm(points[:, 4, :] - center, axis=1)))
        confidence = float(np.clip(1.0 - center_spread / 0.05, 0.0, 1.0))
        return {
            "delivery_platform": {
                "world_pose": {"x": float(center[0]), "y": float(center[1]), "z": float(center[2]), "roll": 0.0, "pitch": 0.0, "yaw": yaw, "frame_id": "world"},
                "orientation": [0.0, 0.0, yaw],
                "width": float(width),
                "depth": float(depth),
                "confidence": confidence,
                "pose_source": "PUBLIC_SENSOR_CALIBRATION",
                "calibrated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                "calibration_method": "manual public RGB ROI + aligned depth + odom/joint FK",
                "samples": len(self.samples),
                "maximum_center_spread_m": center_spread,
            }
        }


def parse_roi(value: str) -> tuple[int, int, int, int]:
    values = tuple(int(part) for part in value.split(","))
    if len(values) != 4:
        raise argparse.ArgumentTypeError("ROI must be x0,y0,x1,y1")
    return values


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--roi", required=True, type=parse_roi, help="platform rectangle in public RGB image: x0,y0,x1,y1")
    parser.add_argument("--frames", type=int, default=5)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--output", type=Path, default=Path("config/scene_calibration.yaml"))
    parser.add_argument("--evidence-dir", type=Path, default=Path("/tmp/m45_delivery_calibration"))
    args = parser.parse_args()
    if args.frames < 3:
        raise SystemExit("at least three public RGB-D frames are required")
    rclpy.init()
    node = DeliveryCalibrationNode(args.roi, required_frames=args.frames, maximum_state_age_sec=0.20)
    deadline = time.monotonic() + args.timeout
    while not node.complete and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not node.complete:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit("public sensor calibration did not obtain enough fresh frames")
    result = node.result()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(yaml.safe_dump(result, allow_unicode=True, sort_keys=False), encoding="utf-8")
    args.evidence_dir.mkdir(parents=True, exist_ok=True)
    image = node.last_rgb.copy()
    cv2.rectangle(image, args.roi[:2], args.roi[2:], (0, 255, 0), 2)
    cv2.imwrite(str(args.evidence_dir / "platform_roi.png"), image)
    serializable_samples = []
    for sample in node.samples:
        serializable_samples.append({key: value.tolist() if isinstance(value, np.ndarray) else value for key, value in sample.items()})
    (args.evidence_dir / "public_sensor_samples.json").write_text(json.dumps(serializable_samples, indent=2), encoding="utf-8")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
