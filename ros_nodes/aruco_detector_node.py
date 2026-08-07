#!/usr/bin/env python3
"""Live shelf-marker localization using only public participant ROS topics."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String

from kinematics.mmk2_fk import MMK2FK
from perception.aruco_backend import MarkerTracker, OpenCVArucoDetector, TimedFrameTransform
from semantic_map import aruco_id_to_slot


class LiveArucoNode(Node):
    def __init__(self) -> None:
        super().__init__("baseline_live_aruco")
        self.declare_parameter("marker_length_m", 0.03)
        self.declare_parameter("minimum_observations", 3)
        self.declare_parameter("window_size", 5)
        self.declare_parameter("maximum_observation_age_sec", 0.50)
        self.declare_parameter("maximum_state_age_sec", 0.20)
        self.declare_parameter("csv_log_path", "/tmp/m45_aruco_observations.csv")

        self.bridge = CvBridge()
        self.detector = OpenCVArucoDetector(
            marker_length_m=float(self.get_parameter("marker_length_m").value)
        )
        self.tracker = MarkerTracker(
            minimum_observations=int(self.get_parameter("minimum_observations").value),
            window_size=int(self.get_parameter("window_size").value),
            maximum_age_sec=float(self.get_parameter("maximum_observation_age_sec").value),
        )
        self.maximum_state_age_sec = float(self.get_parameter("maximum_state_age_sec").value)
        self.csv_path = Path(str(self.get_parameter("csv_log_path").value))
        self.fk = MMK2FK()
        self.base_pos = None
        self.base_quat = None
        self.slide = 0.0
        self.head = [0.0, 0.0]
        self.odom_stamp = None
        self.joint_stamp = None
        self.camera_frame = None
        self.last_logged: dict[int, float] = {}

        self.publisher = self.create_publisher(String, "/baseline/aruco_observations", 10)
        self.create_subscription(CameraInfo, "/head_camera/color/camera_info", self.camera_info_cb, 10)
        self.create_subscription(Image, "/head_camera/color/image_raw", self.image_cb, 10)
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 10)
        self.create_subscription(Odometry, "/slamware_ros_sdk_server_node/odom", self.odom_cb, 10)
        self._prepare_csv()
        self.get_logger().info("live OpenCV ArUco detector ready; dictionary=DICT_4X4_50 length=0.03m")

    @staticmethod
    def stamp_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def camera_info_cb(self, msg: CameraInfo) -> None:
        frame_id = msg.header.frame_id or "head_camera_color_optical_frame"
        self.detector.set_camera_info(
            np.asarray(msg.k, dtype=float).reshape(3, 3),
            np.asarray(msg.d, dtype=float),
            frame_id=frame_id,
        )
        self.camera_frame = frame_id

    def odom_cb(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.base_pos = [p.x, p.y, p.z]
        self.base_quat = [q.w, q.x, q.y, q.z]
        self.odom_stamp = self.stamp_sec(msg.header.stamp)

    def joint_cb(self, msg: JointState) -> None:
        positions = {name: msg.position[index] for index, name in enumerate(msg.name) if index < len(msg.position)}
        self.slide = positions.get("slide_joint", self.slide)
        self.head = [positions.get("head_yaw_joint", self.head[0]), positions.get("head_pitch_joint", self.head[1])]
        self.joint_stamp = self.stamp_sec(msg.header.stamp)

    def camera_to_world(self, timestamp: float) -> np.ndarray | None:
        if self.base_pos is None or self.base_quat is None or self.odom_stamp is None or self.joint_stamp is None:
            return None
        if max(abs(timestamp - self.odom_stamp), abs(timestamp - self.joint_stamp)) > self.maximum_state_age_sec:
            return None
        self.fk.set_base_pose(self.base_pos, self.base_quat)
        self.fk.set_slide_joint(float(self.slide))
        self.fk.set_head_joints([float(self.head[0]), float(self.head[1])])
        position, quaternion = self.fk.get_head_camera_pose()
        transform = np.eye(4)
        transform[:3, 3] = position
        transform[:3, :3] = Rotation.from_quat(quaternion[[1, 2, 3, 0]]).as_matrix()
        return transform

    def image_cb(self, msg: Image) -> None:
        if self.detector.camera is None or self.camera_frame is None:
            return
        timestamp = self.stamp_sec(msg.header.stamp)
        transform = self.camera_to_world(timestamp)
        if transform is None:
            self.get_logger().warn("skip ArUco frame: camera/base state unavailable or stale", throttle_duration_sec=2.0)
            return
        self.detector.set_frame_transform(
            TimedFrameTransform(transform, self.camera_frame, "world", timestamp)
        )
        image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        try:
            observations = self.detector.detect(image, timestamp=timestamp, frame_id=self.camera_frame)
        except (RuntimeError, ValueError) as exc:
            self.get_logger().warn(f"skip ArUco frame: {exc}", throttle_duration_sec=2.0)
            return
        tracks = self.tracker.update(observations, now=timestamp)
        for track in tracks:
            if not track.stable or track.pose is None:
                continue
            payload = self._payload(track, transform)
            self.publisher.publish(String(data=json.dumps(payload, ensure_ascii=False, sort_keys=True)))
            if self.last_logged.get(track.marker_id) != track.last_seen:
                self._append_csv(payload)
                self.last_logged[track.marker_id] = track.last_seen

    def _payload(self, track, transform: np.ndarray) -> dict:
        slot = aruco_id_to_slot(track.marker_id)
        world = np.array([track.pose.x, track.pose.y, track.pose.z, 1.0])
        camera = np.linalg.inv(transform) @ world
        return {
            "marker_id": track.marker_id,
            "shelf": slot.shelf,
            "layer": slot.layer,
            "column": slot.column,
            "timestamp": track.last_seen,
            "camera_pose": list(map(float, camera[:3])),
            "world_pose": [track.pose.x, track.pose.y, track.pose.z],
            "samples": track.observation_count,
            "stable": track.stable,
            "confidence": track.confidence,
            "pose_variance": list(track.pose_variance),
            "pose_source": "PUBLIC_RGB_CAMERAINFO_ODOM_JOINT_FK",
        }

    def _prepare_csv(self) -> None:
        if self.csv_path.exists():
            return
        with self.csv_path.open("w", newline="", encoding="utf-8") as stream:
            csv.DictWriter(stream, fieldnames=self._csv_fields()).writeheader()

    @staticmethod
    def _csv_fields() -> list[str]:
        return ["marker_id", "shelf", "layer", "column", "timestamp", "camera_pose", "world_pose", "samples", "stable", "confidence"]

    def _append_csv(self, payload: dict) -> None:
        row = {key: payload[key] for key in self._csv_fields()}
        row["camera_pose"] = json.dumps(row["camera_pose"])
        row["world_pose"] = json.dumps(row["world_pose"])
        with self.csv_path.open("a", newline="", encoding="utf-8") as stream:
            csv.DictWriter(stream, fieldnames=self._csv_fields()).writerow(row)


def main() -> None:
    rclpy.init()
    node = LiveArucoNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
