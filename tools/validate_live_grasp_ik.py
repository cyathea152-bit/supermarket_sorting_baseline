#!/usr/bin/env python3
"""Validate live slot association and grasp IK without publishing commands."""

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

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray

from core.kinematics_result import validate_ik_solutions
from core.perception import MarkerObservation, ObjectPose
from kinematics.mmk2_kdl import MMK2Kdl
from manipulation import GripperGeometry
from perception.timing import nearest_timed_sample
from semantic_map import PublicSlotProjector, SlotAssociation, aruco_id_to_slot


GRASP_SLIDE_M = 0.11
VISION_SURFACE_TO_CENTER_M = 0.0265
ARM_FEED_FORWARD_OFFSETS_M = (-0.15, -0.12, -0.09, -0.035, 0.0)
LIVE_GRASP_MAX_PROJECTION_DISTANCE_M = 0.25


def calibrated_grasp_center(object_footprint) -> np.ndarray:
    """Estimate the cylinder center; gripper offsets are applied separately."""
    calibrated = np.asarray(object_footprint, dtype=float).copy()
    if calibrated.shape != (3,) or not np.all(np.isfinite(calibrated)):
        raise ValueError("object footprint must contain three finite coordinates")
    calibrated[0] += VISION_SURFACE_TO_CENTER_M
    return calibrated


def make_live_grasp_projector() -> PublicSlotProjector:
    return PublicSlotProjector(
        maximum_distance_m=LIVE_GRASP_MAX_PROJECTION_DISTANCE_M
    )


class LiveGraspIkAdmissionNode(Node):
    def __init__(self, *, minimum_frames: int) -> None:
        super().__init__("m46_live_grasp_ik_admission")
        self.minimum_frames = int(minimum_frames)
        self.gripper_geometry = GripperGeometry.load()
        self.projector = make_live_grasp_projector()
        self.association = SlotAssociation(
            min_frames=self.minimum_frames, max_sample_age_sec=1.0
        )
        self.markers = deque(maxlen=200)
        self.odom_history = deque(maxlen=200)
        self.joint_history = deque(maxlen=200)
        self.target = None
        self.base_xy = None
        self.base_yaw = None
        self.odom_stamp = None
        self.joint_positions = None
        self.joint_stamp = None
        self.create_subscription(String, "/baseline/aruco_observations", self.marker_cb, 10)
        self.create_subscription(Detection3DArray, "/kele/detections", self.detection_cb, 10)
        self.create_subscription(Odometry, "/slamware_ros_sdk_server_node/odom", self.odom_cb, 10)
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 10)

    def reset_target_evidence(self) -> None:
        self.target = None
        self.markers.clear()
        self.association = SlotAssociation(
            min_frames=self.minimum_frames, max_sample_age_sec=1.0
        )

    @staticmethod
    def stamp_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def marker_cb(self, msg: String) -> None:
        payload = json.loads(msg.data)
        timestamp = float(payload["timestamp"])
        world = payload["world_pose"]
        marker_id = int(payload["marker_id"])
        pose = ObjectPose(*map(float, world), "world", timestamp, float(payload["confidence"]))
        self.markers.append(MarkerObservation(marker_id, pose, timestamp))

    def odom_cb(self, msg: Odometry) -> None:
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        sin_yaw = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
        cos_yaw = 1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z)
        self.base_xy = np.asarray([position.x, position.y], dtype=float)
        self.base_yaw = math.atan2(sin_yaw, cos_yaw)
        self.odom_stamp = self.stamp_sec(msg.header.stamp)
        self.odom_history.append((
            self.odom_stamp,
            (self.base_xy.copy(), float(self.base_yaw)),
        ))

    def joint_cb(self, msg: JointState) -> None:
        self.joint_positions = {
            name: float(msg.position[index])
            for index, name in enumerate(msg.name)
            if index < len(msg.position)
        }
        self.joint_stamp = self.stamp_sec(msg.header.stamp)
        self.joint_history.append((self.joint_stamp, dict(self.joint_positions)))

    def detection_cb(self, msg: Detection3DArray) -> None:
        timestamp = self.stamp_sec(msg.header.stamp)
        fresh_markers = tuple(
            marker for marker in self.markers
            if abs(timestamp - marker.timestamp) <= self.projector.maximum_timestamp_skew_sec
        )
        for detection in msg.detections:
            if not detection.results:
                continue
            hypothesis = detection.results[0]
            if hypothesis.hypothesis.class_id != "kele":
                continue
            position = hypothesis.pose.pose.position
            confidence = float(hypothesis.hypothesis.score)
            pose = ObjectPose(position.x, position.y, position.z, "world", timestamp, confidence)
            projection = self.projector.project(pose, fresh_markers)
            if not projection.valid:
                continue
            slot = aruco_id_to_slot(projection.marker.marker_id)
            result = self.association.observe(
                slot, "kele", pose, timestamp=timestamp, confidence=confidence
            )
            if result.graspable:
                self.target = {
                    "aruco_id": slot.aruco_id,
                    "slot": slot.slot_key,
                    "timestamp": timestamp,
                    "confidence": result.confidence,
                    "sample_count": result.sample_count,
                    "object_world_pose": [result.pose.x, result.pose.y, result.pose.z],
                    "marker_world_pose": [
                        projection.marker.pose.x,
                        projection.marker.pose.y,
                        projection.marker.pose.z,
                    ],
                    "projection_distance_m": projection.distance_m,
                    "projection_timestamp_skew_sec": projection.timestamp_skew_sec,
                }
                return

    def ready(self) -> bool:
        return (
            self.target is not None
            and self.base_xy is not None
            and self.base_yaw is not None
            and self.odom_stamp is not None
            and self.joint_positions is not None
            and self.joint_stamp is not None
        )

    @staticmethod
    def world_to_footprint_at(world_xyz, base_xy, base_yaw) -> np.ndarray:
        delta = np.asarray(world_xyz, dtype=float) - np.asarray(
            [base_xy[0], base_xy[1], 0.0], dtype=float
        )
        cosine, sine = math.cos(-base_yaw), math.sin(-base_yaw)
        return np.asarray([
            cosine * delta[0] - sine * delta[1],
            sine * delta[0] + cosine * delta[1],
            delta[2],
        ])

    def time_aligned_public_state(self, timestamp: float, maximum_skew_sec: float = 0.05):
        odom_sample = nearest_timed_sample(timestamp, self.odom_history)
        joint_sample = nearest_timed_sample(timestamp, self.joint_history)
        if odom_sample is None or joint_sample is None:
            return None
        state_skew = max(
            abs(timestamp - odom_sample[0]),
            abs(timestamp - joint_sample[0]),
        )
        if state_skew > maximum_skew_sec:
            return None
        base_xy, base_yaw = odom_sample[1]
        return {
            "base_xy": np.asarray(base_xy, dtype=float),
            "base_yaw": float(base_yaw),
            "odom_stamp": float(odom_sample[0]),
            "joint_positions": dict(joint_sample[1]),
            "joint_stamp": float(joint_sample[0]),
            "skew_sec": float(state_skew),
        }

    def validate_ik(self) -> dict:
        target_timestamp = float(self.target["timestamp"])
        public_state = self.time_aligned_public_state(target_timestamp)
        if public_state is None:
            return {
                "admitted": False,
                "reason": "PUBLIC_STATE_STALE",
                "target": self.target,
                "maximum_slot_projection_distance_m": self.projector.maximum_distance_m,
                "command_publishers_created": 0,
            }
        state_skew = public_state["skew_sec"]
        base_xy = public_state["base_xy"]
        base_yaw = public_state["base_yaw"]
        joint_positions = public_state["joint_positions"]
        object_footprint = calibrated_grasp_center(self.world_to_footprint_at(
            self.target["object_world_pose"], base_xy, base_yaw
        ))
        kdl = MMK2Kdl()
        right_arm = np.asarray([
            joint_positions[f"right_arm_joint{index}"] for index in range(1, 7)
        ])
        reference = np.concatenate([[GRASP_SLIDE_M], right_arm])
        limits = [tuple(kdl.spine.joint_limits)] + [
            tuple(limit) for limit in kdl.right_arm.dh.joints_limit
        ]
        waypoint_results = []
        for offset in ARM_FEED_FORWARD_OFFSETS_M:
            desired_grasp_center = object_footprint.copy()
            desired_grasp_center[0] += offset
            transform = self.gripper_geometry.ee_target_from_grasp_center(
                desired_grasp_center
            )
            solutions = kdl.inverse_kinematics(
                T_left=None,
                T_right=transform,
                ref_pos=reference,
                target_height=GRASP_SLIDE_M,
            )
            result = validate_ik_solutions(solutions, 7, limits)
            waypoint_results.append({
                "forward_offset_m": offset,
                "desired_grasp_center_footprint": desired_grasp_center.tolist(),
                "target_footprint": transform[:3, 3].tolist(),
                "tool_orientation": transform[:3, :3].tolist(),
                "success": result.success,
                "reason": result.reason,
                "joint_positions": list(result.joint_positions),
                "diagnostics": result.diagnostics,
            })
            if not result.success:
                break
            reference = np.asarray(result.joint_positions, dtype=float)
        all_reachable = len(waypoint_results) == len(ARM_FEED_FORWARD_OFFSETS_M) and all(
            result["success"] for result in waypoint_results
        )
        return {
            "admitted": all_reachable and state_skew <= 0.20,
            "reason": (
                "LIVE_ASSOCIATION_AND_FRESH_IK_VALID"
                if all_reachable and state_skew <= 0.20
                else "IK_UNREACHABLE" if not all_reachable else "PUBLIC_STATE_STALE"
            ),
            "target": self.target,
            "base_world_pose": [base_xy[0], base_xy[1], base_yaw],
            "object_center_footprint": object_footprint.tolist(),
            "gripper_geometry": {
                "ee_to_grasp_center": self.gripper_geometry.ee_to_grasp_center.tolist(),
                "finger_length": self.gripper_geometry.finger_length,
                "finger_inner_offset": self.gripper_geometry.finger_inner_offset,
                "effective_grasp_width": self.gripper_geometry.effective_grasp_width,
                "tool_orientation": self.gripper_geometry.rotation_matrix.tolist(),
            },
            "public_state_timestamp_skew_sec": state_skew,
            "maximum_slot_projection_distance_m": self.projector.maximum_distance_m,
            "waypoints": waypoint_results,
            "command_publishers_created": 0,
        }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--minimum-frames", type=int, default=5)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = LiveGraspIkAdmissionNode(minimum_frames=args.minimum_frames)
    deadline = time.monotonic() + args.timeout
    try:
        while not node.ready() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    payload = node.validate_ik() if node.ready() else {
        "admitted": False,
        "reason": "LIVE_ASSOCIATION_OR_PUBLIC_STATE_UNAVAILABLE",
        "maximum_slot_projection_distance_m": node.projector.maximum_distance_m,
        "command_publishers_created": 0,
    }
    args.output.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    node.destroy_node()
    rclpy.shutdown()
    if not payload["admitted"]:
        raise SystemExit(payload["reason"])


if __name__ == "__main__":
    main()
