#!/usr/bin/env python3
"""Record a manually confirmed shelf view using participant-visible ROS topics."""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
import yaml

from perception.aruco_backend import MarkerTracker, OpenCVArucoDetector
from semantic_map import OBSERVATION_POSE_SOURCES, ObservationWorldPose, ShelfObservationPose


def yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def pair(value: str) -> tuple[float, float]:
    try:
        result = tuple(float(part) for part in value.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("range must be min,max") from exc
    if len(result) != 2 or result[0] > result[1] or not all(map(math.isfinite, result)):
        raise argparse.ArgumentTypeError("range must be finite ordered min,max")
    return result


class ShelfObservationCalibrationNode(Node):
    def __init__(self, *, required_frames: int, maximum_state_age_sec: float) -> None:
        super().__init__("m46_shelf_observation_calibrator")
        self.required_frames = required_frames
        self.maximum_state_age_sec = maximum_state_age_sec
        self.bridge = CvBridge()
        self.detector = OpenCVArucoDetector()
        self.tracker = MarkerTracker(minimum_observations=3, maximum_age_sec=0.5)
        self.camera_frame = None
        self.odom = None
        self.odom_stamp = None
        self.scan_stamp = None
        self.clearance = None
        self.joint_stamp = None
        self.head = None
        self.valid_frames = 0
        self.visible_ids: set[int] = set()
        self.last_rgb = None
        self.last_corners: dict[int, list] = {}
        self.create_subscription(CameraInfo, "/head_camera/color/camera_info", self.camera_cb, 10)
        self.create_subscription(Image, "/head_camera/color/image_raw", self.rgb_cb, 10)
        self.create_subscription(Odometry, "/slamware_ros_sdk_server_node/odom", self.odom_cb, 10)
        self.create_subscription(LaserScan, "/slamware_ros_sdk_server_node/scan", self.scan_cb, 10)
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        self.actual_cmd = None

    @staticmethod
    def stamp_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    @property
    def complete(self) -> bool:
        return self.valid_frames >= self.required_frames

    def camera_cb(self, msg: CameraInfo) -> None:
        self.camera_frame = msg.header.frame_id or "head_camera_color_optical_frame"
        self.detector.set_camera_info(np.asarray(msg.k).reshape(3, 3), msg.d, frame_id=self.camera_frame)

    def odom_cb(self, msg: Odometry) -> None:
        self.odom = msg
        self.odom_stamp = self.stamp_sec(msg.header.stamp)

    def scan_cb(self, msg: LaserScan) -> None:
        ranges = np.asarray(msg.ranges, dtype=float)
        valid = ranges[np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)]
        self.clearance = None if not valid.size else float(np.min(valid))
        self.scan_stamp = self.stamp_sec(msg.header.stamp)

    def joint_cb(self, msg: JointState) -> None:
        positions = {name: msg.position[index] for index, name in enumerate(msg.name) if index < len(msg.position)}
        if "head_yaw_joint" in positions and "head_pitch_joint" in positions:
            self.head = (float(positions["head_yaw_joint"]), float(positions["head_pitch_joint"]))
        self.joint_stamp = self.stamp_sec(msg.header.stamp)

    def cmd_cb(self, msg: Twist) -> None:
        self.actual_cmd = (float(msg.linear.x), float(msg.angular.z))

    def base_stopped(self) -> bool:
        if self.odom is None:
            return False
        twist = self.odom.twist.twist
        odom_stopped = abs(twist.linear.x) <= 0.005 and abs(twist.angular.z) <= 0.01
        cmd_stopped = self.actual_cmd is None or (
            abs(self.actual_cmd[0]) <= 0.005 and abs(self.actual_cmd[1]) <= 0.01
        )
        return odom_stopped and cmd_stopped

    def rgb_cb(self, msg: Image) -> None:
        if self.complete or self.detector.camera is None or not self.base_stopped():
            return
        timestamp = self.stamp_sec(msg.header.stamp)
        stamps = (self.odom_stamp, self.scan_stamp, self.joint_stamp)
        if any(stamp is None or abs(timestamp - stamp) > self.maximum_state_age_sec for stamp in stamps):
            return
        if self.clearance is None or self.clearance < 0.55:
            return
        image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        observations = self.detector.detect(image, timestamp=timestamp, frame_id=self.camera_frame)
        tracks = self.tracker.update(observations, now=timestamp)
        self.visible_ids.update(track.marker_id for track in tracks if track.stable)
        self.valid_frames += 1
        self.last_rgb = image
        self.last_corners = {
            marker_id: evidence["corners"]
            for marker_id, evidence in self.detector.last_pixel_evidence.items()
        }

    def result(self, args) -> ShelfObservationPose:
        if not self.complete or self.odom is None or self.head is None or self.clearance is None:
            raise RuntimeError("PUBLIC_SENSOR_CALIBRATION_INCOMPLETE")
        if not (args.pan_range[0] <= self.head[0] <= args.pan_range[1]):
            raise RuntimeError("CURRENT_HEAD_PAN_OUTSIDE_CONFIRMED_RANGE")
        if not (args.tilt_range[0] <= self.head[1] <= args.tilt_range[1]):
            raise RuntimeError("CURRENT_HEAD_TILT_OUTSIDE_CONFIRMED_RANGE")
        pose = self.odom.pose.pose
        return ShelfObservationPose(
            name=args.name,
            world_pose=ObservationWorldPose(float(pose.position.x), float(pose.position.y), yaw_from_quaternion(pose.orientation)),
            shelf=args.shelf,
            allowed_head_pan_range=args.pan_range,
            allowed_head_tilt_range=args.tilt_range,
            minimum_clearance=float(self.clearance),
            visible_marker_ids_observed=tuple(self.visible_ids),
            source=args.source,
            calibrated_at=datetime.now(timezone.utc).isoformat(),
            confidence=float(min(1.0, self.valid_frames / self.required_frames) * (0.8 if self.visible_ids else 0.4)),
        )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", required=True)
    parser.add_argument("--shelf", required=True, choices=tuple("ABCDE"))
    parser.add_argument("--pan-range", required=True, type=pair)
    parser.add_argument("--tilt-range", required=True, type=pair)
    parser.add_argument("--source", required=True, choices=sorted(OBSERVATION_POSE_SOURCES))
    parser.add_argument("--confirm-visible-shelf", action="store_true", help="operator confirms the named shelf in public RGB")
    parser.add_argument("--frames", type=int, default=10)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--output", type=Path, default=Path("config/shelf_observation_poses.yaml"))
    parser.add_argument("--evidence-dir", type=Path, default=Path("/tmp/m46_shelf_observation"))
    parser.add_argument("--coverage-csv", type=Path)
    args = parser.parse_args()
    if not args.confirm_visible_shelf:
        raise SystemExit("manual public RGB shelf confirmation is required")
    if args.frames < 3:
        raise SystemExit("at least three fresh public frames are required")
    rclpy.init()
    node = ShelfObservationCalibrationNode(required_frames=args.frames, maximum_state_age_sec=0.20)
    deadline = time.monotonic() + args.timeout
    while not node.complete and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.complete:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit("fresh stationary public sensor frames were insufficient")
    pose = node.result(args)
    if args.coverage_csv is not None:
        with args.coverage_csv.open(newline="", encoding="utf-8") as stream:
            rows = tuple(csv.DictReader(stream))
        marker_ids = tuple(
            int(row["aruco_id"])
            for row in rows
            if row["observed"].lower() == "true"
            and args.name in (row.get("observation_poses", "") or args.name).split("|")
        )
        pose = replace(
            pose,
            visible_marker_ids_observed=marker_ids,
            confidence=max(pose.confidence, 0.9 if marker_ids else pose.confidence),
        )
    payload = yaml.safe_load(args.output.read_text(encoding="utf-8")) if args.output.exists() else {}
    payload = payload or {}
    existing = [item for item in payload.get("shelf_observation_poses", []) if item.get("name") != pose.name]
    payload["shelf_observation_poses"] = existing + [pose.as_dict()]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(yaml.safe_dump(payload, allow_unicode=True, sort_keys=False), encoding="utf-8")
    args.evidence_dir.mkdir(parents=True, exist_ok=True)
    annotated = node.last_rgb.copy()
    for marker_id, corners in node.last_corners.items():
        points = np.rint(np.asarray(corners)).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(annotated, [points], True, (0, 255, 0), 2)
        cv2.putText(annotated, f"id={marker_id}", tuple(points[0, 0]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    cv2.imwrite(str(args.evidence_dir / f"{args.name}.png"), annotated)
    (args.evidence_dir / f"{args.name}.json").write_text(
        json.dumps({**pose.as_dict(), "valid_frame_count": node.valid_frames}, indent=2), encoding="utf-8"
    )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
