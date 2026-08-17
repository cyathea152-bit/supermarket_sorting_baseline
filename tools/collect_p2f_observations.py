#!/usr/bin/env python3
"""Collect joined M4.6-P2f evidence without publishing robot commands."""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys
import time

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from manipulation import ObservationQuality
from perception.p2f_observation import (
    ObservationWindow,
    PublicObservationSample,
    noise_statistics,
    window_noise_statistics,
)
from perception.timing import nearest_timed_sample


REQUIRED_JOINTS = (
    "slide_joint", "head_yaw_joint", "head_pitch_joint",
    "right_arm_joint1", "right_arm_joint2", "right_arm_joint3",
    "right_arm_joint4", "right_arm_joint5", "right_arm_joint6",
)


class P2fObservationCollector(Node):
    def __init__(self, *, marker_id: int, minimum_samples: int, maximum_time_skew_sec: float) -> None:
        super().__init__("m46_p2f_observation_collector")
        self.marker_id = int(marker_id)
        self.window = ObservationWindow(
            minimum_samples=minimum_samples,
            maximum_time_skew_sec=maximum_time_skew_sec,
        )
        self.maximum_time_skew_sec = float(maximum_time_skew_sec)
        self.markers = deque(maxlen=300)
        self.joints = deque(maxlen=500)
        self.odom = deque(maxlen=500)
        self.rejected = []
        self.partial_quality = []
        self.create_subscription(String, "/baseline/aruco_observations", self.marker_cb, 50)
        self.create_subscription(String, "/kele/observation_quality", self.quality_cb, 50)
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 50)
        self.create_subscription(Odometry, "/slamware_ros_sdk_server_node/odom", self.odom_cb, 50)

    @staticmethod
    def stamp_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def marker_cb(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if int(payload["marker_id"]) != self.marker_id:
                return
            camera = payload.get("camera_pose")
            if camera is None:
                return
            self.markers.append((float(payload["timestamp"]), payload))
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return

    def joint_cb(self, msg: JointState) -> None:
        positions = {
            name: float(msg.position[index])
            for index, name in enumerate(msg.name)
            if index < len(msg.position)
        }
        if all(name in positions for name in REQUIRED_JOINTS):
            self.joints.append((self.stamp_sec(msg.header.stamp), positions))

    def odom_cb(self, msg: Odometry) -> None:
        position = msg.pose.pose.position
        quaternion = msg.pose.pose.orientation
        sine = 2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
        cosine = 1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)
        self.odom.append((
            self.stamp_sec(msg.header.stamp),
            (float(position.x), float(position.y), float(math.atan2(sine, cosine))),
        ))

    def quality_cb(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if payload.get("class") != "kele":
                return
            timestamp = float(payload["image_timestamp"])
            self.partial_quality.append(payload)
            marker = nearest_timed_sample(timestamp, self.markers)
            joints = nearest_timed_sample(timestamp, self.joints)
            odom = nearest_timed_sample(timestamp, self.odom)
            if marker is None or joints is None or odom is None:
                self.rejected.append({"rgb_timestamp": timestamp, "reason": "PUBLIC_SAMPLE_MISSING"})
                return
            marker_payload = marker[1]
            object_world = tuple(map(float, payload["object_world_pose"]))
            marker_world = tuple(map(float, marker_payload["world_pose"]))
            projection_distance = math.dist(object_world, marker_world)
            if projection_distance > 0.25:
                self.rejected.append({
                    "rgb_timestamp": timestamp,
                    "reason": "OBJECT_OUTSIDE_FRESH_MARKER_NEIGHBORHOOD",
                    "projection_distance_m": projection_distance,
                })
                return
            timestamps = (
                timestamp,
                float(payload["depth_timestamp"]),
                float(joints[0]),
                float(odom[0]),
                float(marker[0]),
            )
            maximum_skew = max(timestamps) - min(timestamps)
            depth = payload["depth"]
            quality = ObservationQuality(
                detection_confidence=float(payload["confidence"]),
                valid_depth_ratio=float(depth["valid_ratio"]),
                depth_mad=float(depth["mad_m"]),
                bbox_truncation=float(payload["bbox_truncation"]),
                occlusion_indicator=bool(payload["occlusion_indicator"]),
                marker_stability=bool(marker_payload["stable"]),
                timestamp_alignment=float(maximum_skew),
                maximum_timestamp_alignment=self.maximum_time_skew_sec,
            )
            positions = joints[1]
            sample = PublicObservationSample(
                rgb_timestamp=timestamp,
                depth_timestamp=float(payload["depth_timestamp"]),
                joint_timestamp=float(joints[0]),
                odom_timestamp=float(odom[0]),
                marker_timestamp=float(marker[0]),
                marker_id=self.marker_id,
                object_camera_pose=tuple(map(float, payload["object_camera_pose"])),
                object_world_pose=object_world,
                marker_camera_pose=tuple(map(float, marker_payload["camera_pose"])),
                marker_world_pose=marker_world,
                bbox=tuple(map(float, payload["bbox"])),
                confidence=float(payload["confidence"]),
                valid_depth_count=int(depth["valid_count"]),
                valid_depth_ratio=float(depth["valid_ratio"]),
                depth_median_m=float(depth["median_m"]),
                depth_mad_m=float(depth["mad_m"]),
                depth_percentiles_m=tuple(map(float, depth["percentiles_m"])),
                odom_pose=tuple(map(float, odom[1])),
                spine=float(positions["slide_joint"]),
                head_joints=(
                    float(positions["head_yaw_joint"]),
                    float(positions["head_pitch_joint"]),
                ),
                arm_joints=tuple(
                    float(positions[f"right_arm_joint{index}"])
                    for index in range(1, 7)
                ),
                quality=quality,
            )
            accepted = self.window.add(sample)
            if not accepted:
                self.rejected.append({
                    "rgb_timestamp": timestamp,
                    "reason": "OBSERVATION_QUALITY_INVALID",
                    "quality_reasons": list(quality.invalid_reasons),
                    "maximum_time_skew_sec": maximum_skew,
                })
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            self.rejected.append({"reason": "SAMPLE_PARSE_ERROR", "detail": str(exc)})

    def payload(self, *, phase: str, duration_sec: float) -> dict:
        qualified = self.window.qualified_samples
        statistics = None
        if qualified:
            statistics = {
                name: value.as_dict()
                for name, value in window_noise_statistics(qualified).items()
            }
        all_statistics = None
        if self.window.samples:
            all_statistics = {
                name: value.as_dict()
                for name, value in window_noise_statistics(self.window.samples).items()
            }
        best_by_timestamp = {}
        for item in self.partial_quality:
            timestamp = float(item["image_timestamp"])
            current = best_by_timestamp.get(timestamp)
            if current is None or float(item["confidence"]) > float(current["confidence"]):
                best_by_timestamp[timestamp] = item
        partial = [best_by_timestamp[key] for key in sorted(best_by_timestamp)]
        partial_noise = None
        if partial:
            partial_noise = {
                "object_camera": noise_statistics([
                    item["object_camera_pose"] for item in partial
                ]).as_dict(),
                "object_world": noise_statistics([
                    item["object_world_pose"] for item in partial
                ]).as_dict(),
                "depth_median": noise_statistics([
                    [item["depth"]["median_m"]] for item in partial
                ]).as_dict(),
                "bbox": noise_statistics([item["bbox"] for item in partial]).as_dict(),
            }
        return {
            "phase": phase,
            "duration_sec": duration_sec,
            "marker_id": self.marker_id,
            "sample_count": len(self.window.samples),
            "qualified_sample_count": len(qualified),
            "minimum_required_samples": self.window.minimum_samples,
            "ready": self.window.ready,
            "marker_refresh_count": self.window.marker_refresh_count,
            "marker_refreshed_each_sample": self.window.marker_refreshed_each_sample,
            "maximum_observed_time_skew_sec": max(
                (sample.maximum_time_skew_sec for sample in self.window.samples),
                default=math.inf,
            ),
            "noise": statistics,
            "all_sample_noise": all_statistics,
            "partial_object_sample_count": len(partial),
            "partial_object_noise": partial_noise,
            "partial_object_samples": partial,
            "samples": [sample.as_dict() for sample in self.window.samples],
            "rejected": self.rejected,
        }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--phase", required=True)
    parser.add_argument("--marker-id", required=True, type=int)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--minimum-samples", type=int, default=10)
    parser.add_argument("--maximum-time-skew", type=float, default=0.05)
    args = parser.parse_args()
    if args.duration < 5.0:
        raise SystemExit("P2F_DURATION_MUST_BE_AT_LEAST_5_SECONDS")
    rclpy.init()
    node = P2fObservationCollector(
        marker_id=args.marker_id,
        minimum_samples=args.minimum_samples,
        maximum_time_skew_sec=args.maximum_time_skew,
    )
    started = time.monotonic()
    try:
        while time.monotonic() - started < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
    except ExternalShutdownException:
        pass
    payload = node.payload(phase=args.phase, duration_sec=time.monotonic() - started)
    args.output.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    node.destroy_node()
    rclpy.shutdown()
    if not payload["ready"]:
        raise SystemExit("P2F_OBSERVATION_WINDOW_NOT_READY")
    if not payload["marker_refreshed_each_sample"]:
        raise SystemExit("P2F_MARKER_NOT_REFRESHED_EACH_SAMPLE")


if __name__ == "__main__":
    main()
