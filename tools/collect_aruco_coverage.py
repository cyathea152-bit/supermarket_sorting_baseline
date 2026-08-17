#!/usr/bin/env python3
"""Safely scan the head and build an honest 0..44 ArUco coverage CSV."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64MultiArray

from perception.aruco_backend import MarkerTracker, OpenCVArucoDetector
from semantic_map import ArucoCoverageMatrix, HeadScanSafetyGate, MarkerCoverageObservation


def values(value: str) -> tuple[float, ...]:
    try:
        result = tuple(float(part) for part in value.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("values must be comma-separated numbers") from exc
    if not result or not all(map(math.isfinite, result)):
        raise argparse.ArgumentTypeError("values must be finite")
    return result


class CoverageCollectorNode(Node):
    def __init__(self, args) -> None:
        super().__init__("m46_aruco_coverage_collector")
        self.args = args
        self.bridge = CvBridge()
        self.detector = OpenCVArucoDetector()
        self.tracker = MarkerTracker(minimum_observations=3, maximum_age_sec=0.5)
        self.matrix = ArucoCoverageMatrix(minimum_stable_frames=3)
        self.gate = HeadScanSafetyGate()
        self.camera_frame = None
        self.head = None
        self.odom_motion = None
        self.actual_motion = None
        self.last_odom_monotonic = None
        self.last_actual_monotonic = None
        self.capture_enabled = False
        self.active_pan = 0.0
        self.active_tilt = 0.0
        self.evidence_keys: set[tuple[int, float, float]] = set()
        self.image_frames = 0
        self.zero_publisher = self.create_publisher(TwistStamped, "/baseline/cmd_vel_desired", 10)
        self.head_publisher = self.create_publisher(Float64MultiArray, "/head_forward_position_controller/commands", 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        self.create_subscription(Odometry, "/slamware_ros_sdk_server_node/odom", self.odom_cb, 10)
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 10)
        self.create_subscription(CameraInfo, "/head_camera/color/camera_info", self.camera_cb, 10)
        self.create_subscription(Image, "/head_camera/color/image_raw", self.image_cb, 10)

    def publish_zero(self) -> None:
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "base_footprint"
        self.zero_publisher.publish(message)

    def cmd_cb(self, msg: Twist) -> None:
        self.actual_motion = (float(msg.linear.x), float(msg.angular.z))
        self.last_actual_monotonic = time.monotonic()

    def odom_cb(self, msg: Odometry) -> None:
        self.odom_motion = (float(msg.twist.twist.linear.x), float(msg.twist.twist.angular.z))
        self.last_odom_monotonic = time.monotonic()

    def joint_cb(self, msg: JointState) -> None:
        positions = {name: msg.position[index] for index, name in enumerate(msg.name) if index < len(msg.position)}
        if "head_yaw_joint" in positions and "head_pitch_joint" in positions:
            self.head = (float(positions["head_yaw_joint"]), float(positions["head_pitch_joint"]))

    def camera_cb(self, msg: CameraInfo) -> None:
        self.camera_frame = msg.header.frame_id or "head_camera_color_optical_frame"
        self.detector.set_camera_info(np.asarray(msg.k).reshape(3, 3), msg.d, frame_id=self.camera_frame)

    def safely_stopped(self) -> bool:
        now = time.monotonic()
        if (
            self.actual_motion is None or self.odom_motion is None
            or self.last_actual_monotonic is None or self.last_odom_monotonic is None
            or now - self.last_actual_monotonic > 0.25
            or now - self.last_odom_monotonic > 0.25
        ):
            return False
        return self.gate.permits(
            desired_linear=0.0,
            desired_angular=0.0,
            actual_linear=self.actual_motion[0],
            actual_angular=self.actual_motion[1],
            odom_linear=self.odom_motion[0],
            odom_angular=self.odom_motion[1],
        )

    def command_head(self, pan: float, tilt: float) -> None:
        if not self.safely_stopped():
            raise RuntimeError("HEAD_SCAN_REQUIRES_BASE_STOP")
        self.head_publisher.publish(Float64MultiArray(data=[float(pan), float(tilt)]))

    def image_cb(self, msg: Image) -> None:
        if not self.capture_enabled or not self.safely_stopped() or self.detector.camera is None:
            return
        timestamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        observations = self.detector.detect(image, timestamp=timestamp, frame_id=self.camera_frame)
        tracks = {track.marker_id: track for track in self.tracker.update(observations, now=timestamp)}
        for observation in observations:
            track = tracks[observation.marker_id]
            pixel = self.detector.last_pixel_evidence[observation.marker_id]
            evidence_path = None
            evidence_key = (observation.marker_id, self.active_pan, self.active_tilt)
            if track.stable and evidence_key not in self.evidence_keys:
                annotated = image.copy()
                points = np.rint(np.asarray(pixel["corners"])).astype(np.int32).reshape(-1, 1, 2)
                cv2.polylines(annotated, [points], True, (0, 255, 0), 2)
                cv2.putText(annotated, f"id={observation.marker_id}", tuple(points[0, 0]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                filename = f"marker_{observation.marker_id}_pan_{self.active_pan:+.3f}_tilt_{self.active_tilt:+.3f}.png"
                destination = self.args.evidence_dir / filename
                if cv2.imwrite(str(destination), annotated):
                    evidence_path = str(destination)
                    self.evidence_keys.add(evidence_key)
            variance = max(track.pose_variance) if track.stable else 0.0
            camera_xyz = np.array([
                observation.pose.x, observation.pose.y, observation.pose.z
            ])
            self.matrix.record(MarkerCoverageObservation(
                aruco_id=observation.marker_id,
                observation_pose=self.args.observation_pose_name,
                frame_id=observation.pose.frame_id,
                stable=track.stable,
                pixel_edge=float(pixel["minimum_side_pixels"]),
                pose_variance=float(variance),
                view_distance=float(np.linalg.norm(camera_xyz)),
                head_pan=self.active_pan,
                head_tilt=self.active_tilt,
                evidence_png=evidence_path,
            ))
        self.image_frames += 1

    def wait_ready(self, timeout: float) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.publish_zero()
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.safely_stopped() and self.head is not None and self.detector.camera is not None:
                return
        raise RuntimeError("PUBLIC_BASE_OR_CAMERA_STATE_UNAVAILABLE")

    def settle_head(self, pan: float, tilt: float) -> None:
        deadline = time.monotonic() + self.args.settle_timeout
        stable_since = None
        while time.monotonic() < deadline:
            self.publish_zero()
            rclpy.spin_once(self, timeout_sec=0.05)
            self.command_head(pan, tilt)
            converged = self.head is not None and abs(self.head[0] - pan) <= 0.015 and abs(self.head[1] - tilt) <= 0.015
            if converged:
                stable_since = stable_since or time.monotonic()
                if time.monotonic() - stable_since >= 0.5:
                    return
            else:
                stable_since = None
        raise RuntimeError(f"HEAD_JOINT_DID_NOT_SETTLE pan={pan} tilt={tilt}")

    def capture(self, pan: float, tilt: float) -> None:
        self.active_pan, self.active_tilt = pan, tilt
        self.tracker = MarkerTracker(minimum_observations=3, maximum_age_sec=0.5)
        self.capture_enabled = True
        deadline = time.monotonic() + self.args.dwell
        while time.monotonic() < deadline:
            self.publish_zero()
            rclpy.spin_once(self, timeout_sec=0.05)
            if not self.safely_stopped():
                self.capture_enabled = False
                raise RuntimeError("BASE_MOVED_DURING_HEAD_SCAN")
        self.capture_enabled = False


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--observation-pose-name", required=True)
    parser.add_argument("--pan-range", required=True, type=values)
    parser.add_argument("--tilt-range", required=True, type=values)
    parser.add_argument("--pan-values", required=True, type=values)
    parser.add_argument("--tilt-values", required=True, type=values)
    parser.add_argument("--dwell", type=float, default=2.0)
    parser.add_argument("--settle-timeout", type=float, default=5.0)
    parser.add_argument("--ready-timeout", type=float, default=5.0)
    parser.add_argument("--output", type=Path, default=Path("diagnostics/m46_aruco_coverage.csv"))
    parser.add_argument("--evidence-dir", type=Path, default=Path("/tmp/m46_aruco_coverage_evidence"))
    args = parser.parse_args()
    if len(args.pan_range) != 2 or len(args.tilt_range) != 2:
        raise SystemExit("pan-range and tilt-range must contain min,max")
    if args.pan_range[0] > args.pan_range[1] or args.tilt_range[0] > args.tilt_range[1]:
        raise SystemExit("confirmed head ranges must be ordered")
    if any(not args.pan_range[0] <= value <= args.pan_range[1] for value in args.pan_values):
        raise SystemExit("pan scan value exceeds manually confirmed range")
    if any(not args.tilt_range[0] <= value <= args.tilt_range[1] for value in args.tilt_values):
        raise SystemExit("tilt scan value exceeds manually confirmed range")
    args.evidence_dir.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = CoverageCollectorNode(args)
    try:
        node.wait_ready(args.ready_timeout)
        for tilt in args.tilt_values:
            for pan in args.pan_values:
                node.settle_head(pan, tilt)
                node.capture(pan, tilt)
        node.matrix.write_csv(args.output)
        summary = {
            "observed_count": len(node.matrix.observed_ids()),
            "validated_count": len(node.matrix.validated_ids()),
            "observed_ids": node.matrix.observed_ids(),
            "validated_ids": node.matrix.validated_ids(),
            "missing_ids": tuple(marker_id for marker_id in range(45) if marker_id not in node.matrix.observed_ids()),
            "image_frame_count": node.image_frames,
            "observation_pose": args.observation_pose_name,
            "pan_values": args.pan_values,
            "tilt_values": args.tilt_values,
        }
        args.output.with_suffix(".json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    finally:
        node.publish_zero()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
