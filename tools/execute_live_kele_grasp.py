#!/usr/bin/env python3
"""Execute one safety-gated kele grasp and record synchronized public evidence."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import time

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float64MultiArray, String
from scipy.spatial.transform import Rotation

from manipulation import (
    CarryEvidence,
    CarryMonitor,
    CarryStatus,
    EvidenceManipulationState,
    GraspDetectionEvidence,
    GraspEvidence,
    GraspEvidenceRecorder,
    GraspEvidenceSample,
    ObjectDisplacementGuard,
    ObjectDisplacementStatus,
    GraspVerification,
    ObjectFollowAnalyzer,
    PreCloseAlignmentCheck,
    PreCloseAlignmentStatus,
    VerificationStatus,
    DisplacementClassification,
    ObservationQuality,
    SlotRelativeDisplacementEstimator,
    SlotRelativeObservation,
)
from kinematics.mmk2_fk import MMK2FK
from tools.validate_live_grasp_ik import (
    GRASP_SLIDE_M,
    LiveGraspIkAdmissionNode,
    calibrated_grasp_center,
)


JOINT_CONVERGENCE_TOLERANCE_RAD = 0.055
JOINT_CARTESIAN_FALLBACK_LIMIT_RAD = 0.08
CARTESIAN_POSITION_TOLERANCE_M = 0.025
CARTESIAN_ORIENTATION_TOLERANCE_RAD = 0.08
GRIPPER_CLOSED_POSITION = 0.08
GRIPPER_SETTLE_TIME_SEC = 2.0
GRASP_HEAD_PAN_RAD = -0.05
GRASP_HEAD_TILT_RAD = -0.20
HEAD_CONVERGENCE_TOLERANCE_RAD = 0.03


def footprint_transform_to_world(
    footprint_transform: np.ndarray, base_xy: np.ndarray, base_yaw: float
) -> np.ndarray:
    transform = np.eye(4)
    cosine, sine = math.cos(base_yaw), math.sin(base_yaw)
    transform[:3, :3] = np.asarray([
        [cosine, -sine, 0.0],
        [sine, cosine, 0.0],
        [0.0, 0.0, 1.0],
    ])
    transform[:2, 3] = np.asarray(base_xy, dtype=float)
    return transform @ np.asarray(footprint_transform, dtype=float)


def project_world_point(
    world_xyz: np.ndarray, camera_to_world: np.ndarray, camera_matrix: np.ndarray
) -> tuple[int, int] | None:
    point = np.linalg.inv(camera_to_world) @ np.asarray([*world_xyz, 1.0], dtype=float)
    if not np.all(np.isfinite(point)) or point[2] <= 0.0:
        return None
    pixel = np.asarray(camera_matrix, dtype=float) @ point[:3]
    if not np.all(np.isfinite(pixel)) or pixel[2] <= 0.0:
        return None
    return int(round(pixel[0] / pixel[2])), int(round(pixel[1] / pixel[2]))


def cartesian_pose_error(target: np.ndarray, measured: np.ndarray) -> tuple[float, float]:
    position_error = float(np.linalg.norm(target[:3, 3] - measured[:3, 3]))
    relative_rotation = target[:3, :3].T @ measured[:3, :3]
    cosine = float(np.clip((np.trace(relative_rotation) - 1.0) * 0.5, -1.0, 1.0))
    return position_error, float(math.acos(cosine))


def carry_status_to_held_after_lift(status: CarryStatus) -> bool | None:
    if status is CarryStatus.HELD:
        return True
    if status is CarryStatus.LOST:
        return False
    return None


def grasp_posture_converged(joint_positions: dict[str, float]) -> bool:
    required = ("slide_joint", "head_yaw_joint", "head_pitch_joint")
    if any(name not in joint_positions for name in required):
        return False
    return (
        abs(float(joint_positions["slide_joint"]) - GRASP_SLIDE_M) < 0.02
        and abs(float(joint_positions["head_yaw_joint"]) - GRASP_HEAD_PAN_RAD)
        < HEAD_CONVERGENCE_TOLERANCE_RAD
        and abs(float(joint_positions["head_pitch_joint"]) - GRASP_HEAD_TILT_RAD)
        < HEAD_CONVERGENCE_TOLERANCE_RAD
    )


def planned_ee_transform_from_waypoint(waypoint: dict) -> np.ndarray:
    rotation = np.asarray(waypoint["tool_orientation"], dtype=float)
    translation = np.asarray(waypoint["target_footprint"], dtype=float)
    if rotation.shape != (3, 3) or translation.shape != (3,):
        raise ValueError("planned EE waypoint must contain a 3x3 orientation and xyz target")
    if not np.all(np.isfinite(rotation)) or not np.all(np.isfinite(translation)):
        raise ValueError("planned EE waypoint must be finite")
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6) or not np.isclose(
        np.linalg.det(rotation), 1.0, atol=1e-6
    ):
        raise ValueError("planned EE tool orientation must be a proper rotation")
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def pregrasp_approval_matches_current(
    approval: dict | None,
    current: dict | None,
    *,
    maximum_center_drift_m: float = 0.015,
) -> bool:
    if not isinstance(approval, dict) or not isinstance(current, dict):
        return False
    if approval.get("operator_decision") != "APPROVED":
        return False
    if approval.get("alignment_status") != PreCloseAlignmentStatus.ALIGNED.value:
        return False
    if current.get("alignment_status") != PreCloseAlignmentStatus.ALIGNED.value:
        return False
    if approval.get("aruco_id") != current.get("aruco_id"):
        return False
    if approval.get("slot") != current.get("slot"):
        return False
    try:
        approved_center = np.asarray(
            approval["predicted_grasp_center_footprint"], dtype=float
        )
        current_center = np.asarray(
            current["predicted_grasp_center_footprint"], dtype=float
        )
        approved_orientation = np.asarray(approval["tool_orientation"], dtype=float)
        current_orientation = np.asarray(current["tool_orientation"], dtype=float)
        displacement = float(current["maximum_object_displacement_m"])
        allowed_displacement = float(current["maximum_allowed_displacement_m"])
    except (KeyError, TypeError, ValueError):
        return False
    return (
        approved_center.shape == (3,)
        and current_center.shape == (3,)
        and np.all(np.isfinite(approved_center))
        and np.all(np.isfinite(current_center))
        and float(np.linalg.norm(approved_center - current_center))
        <= maximum_center_drift_m
        and approved_orientation.shape == (3, 3)
        and current_orientation.shape == (3, 3)
        and np.allclose(approved_orientation, current_orientation, atol=1e-6)
        and displacement <= allowed_displacement
    )


class LiveKeleGraspNode(LiveGraspIkAdmissionNode):
    def __init__(
        self,
        *,
        minimum_frames: int,
        output_dir: Path,
        state_timeout_sec: float,
        stop_after_pregrasp: bool = False,
        approved_pregrasp_review: Path | None = None,
    ) -> None:
        super().__init__(minimum_frames=minimum_frames)
        self._node_name = "m46_live_kele_grasp"
        self.output_dir = output_dir
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.state_timeout_sec = float(state_timeout_sec)
        self.stop_after_pregrasp = bool(stop_after_pregrasp)
        self.approved_pregrasp_review = (
            None
            if approved_pregrasp_review is None
            else json.loads(approved_pregrasp_review.read_text(encoding="utf-8"))
        )
        self.bridge = CvBridge()
        self.recorder = GraspEvidenceRecorder(maximum_timestamp_skew_sec=0.05)
        self.alignment_check = PreCloseAlignmentCheck.load(self.gripper_geometry)
        self.displacement_guard = ObjectDisplacementGuard.load()
        self.slot_displacement_estimator = SlotRelativeDisplacementEstimator(
            maximum_displacement_m=self.displacement_guard.maximum_displacement_m,
            minimum_stable_samples=3,
        )
        self.follow_analyzer = ObjectFollowAnalyzer()
        self.grasp_verifier = GraspVerification()
        self.carry_monitor = CarryMonitor()
        self.lock_publisher = self.create_publisher(Bool, "/baseline/manipulation_lock", 10)
        self.spine_publisher = self.create_publisher(
            Float64MultiArray, "/spine_forward_position_controller/commands", 5
        )
        self.right_arm_publisher = self.create_publisher(
            Float64MultiArray, "/right_arm_forward_position_controller/commands", 5
        )
        self.head_publisher = self.create_publisher(
            Float64MultiArray, "/head_forward_position_controller/commands", 5
        )
        self.create_subscription(Image, "/kele/result_image", self.image_cb, 10)
        self.create_subscription(String, "/kele/observation_quality", self.observation_quality_cb, 10)
        self.create_subscription(
            CameraInfo, "/head_camera/color/camera_info", self.camera_info_cb, 10
        )
        self.timer = self.create_timer(0.02, self.tick)
        self.state = "WAIT_POSTURE"
        self.state_started = time.monotonic()
        self.initialized = False
        self.finished = False
        self.outcome = None
        self.ik_payload = None
        self.waypoint_commands = []
        self.waypoint_index = 0
        self.slide_command = 0.0
        self.slide_target = 0.0
        self.trajectory_spine_height = GRASP_SLIDE_M
        self.arm_command = np.zeros(6)
        self.arm_target = np.zeros(6)
        self.gripper_command = 0.0
        self.gripper_target = 0.0
        self.pending_keyframe = None
        self.last_object_world = None
        self.initial_object_world = None
        self.close_command_sent = False
        self.last_object_timestamp = None
        self.last_detection_bbox = None
        self.latest_image = None
        self.latest_image_timestamp = None
        self.camera_matrix = None
        self.camera_fk = MMK2FK()
        self.feed_trajectory = []
        self.preclose_alignment = None
        self.preclose_overlay_path = None
        self.pregrasp_alignment = None
        self.pregrasp_overlay_path = None
        self.pregrasp_review_path = None
        self.pregrasp_review_ready = False
        self.latest_pregrasp_review = None
        self.latest_marker_pixels = {}
        self.latest_observation_quality = None
        self.baseline_observations = []
        self.post_pregrasp_observations = []
        self.slot_displacement_result = None
        self.last_feed_guard_status = None

    def observation_quality_cb(self, msg) -> None:
        try:
            self.latest_observation_quality = json.loads(msg.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            self.latest_observation_quality = None

    def marker_cb(self, msg) -> None:
        payload = json.loads(msg.data)
        marker_id = int(payload["marker_id"])
        corners = payload.get("image_corners")
        if corners is not None:
            self.latest_marker_pixels[marker_id] = {
                "timestamp": float(payload["timestamp"]),
                "corners": corners,
            }
        super().marker_cb(msg)

    def detection_cb(self, msg) -> None:
        if self.state in {"WAIT_POSTURE", "WAIT_ADMISSION"}:
            super().detection_cb(msg)
        if self.state in {
            "BASELINE_EVIDENCE", "PREGRASP", "FEED", "PRECLOSE_CHECK", "CLOSE", "LIFT", "RETREAT", "CARRY_CHECK"
        }:
            self.record_detection_message(msg)

    def camera_info_cb(self, msg: CameraInfo) -> None:
        self.camera_matrix = np.asarray(msg.k, dtype=float).reshape(3, 3)

    def initialize_commands(self) -> bool:
        if self.joint_positions is None:
            return False
        self.slide_command = float(self.joint_positions["slide_joint"])
        self.slide_target = GRASP_SLIDE_M
        self.arm_command = np.asarray([
            self.joint_positions[f"right_arm_joint{index}"] for index in range(1, 7)
        ])
        self.arm_target = self.arm_command.copy()
        self.gripper_command = float(self.joint_positions["right_arm_eef_gripper_joint"])
        self.gripper_target = self.gripper_command
        self.initialized = True
        return True

    def enter_state(self, state: str, *, keyframe: str | None = None) -> None:
        self.state = state
        self.state_started = time.monotonic()
        self.pending_keyframe = keyframe
        self.get_logger().info(f"live grasp state={state}")

    def motion_converged(self) -> bool:
        if self.joint_positions is None:
            return False
        measured_slide = float(self.joint_positions["slide_joint"])
        slide_error = abs(measured_slide - self.slide_target)
        arm_measured = np.asarray([
            self.joint_positions[f"right_arm_joint{index}"] for index in range(1, 7)
        ])
        arm_error = float(np.max(np.abs(arm_measured - self.arm_target)))
        arm_converged = arm_error < JOINT_CONVERGENCE_TOLERANCE_RAD
        if not arm_converged and arm_error < JOINT_CARTESIAN_FALLBACK_LIMIT_RAD:
            target_transform = self._live_kdl.forward_kinematics(
                np.concatenate([[self.slide_target], self.arm_target]), index="right"
            )[1]
            measured_transform = self._live_kdl.forward_kinematics(
                np.concatenate([[measured_slide], arm_measured]), index="right"
            )[1]
            position_error, orientation_error = cartesian_pose_error(
                target_transform, measured_transform
            )
            arm_converged = (
                position_error <= CARTESIAN_POSITION_TOLERANCE_M
                and orientation_error <= CARTESIAN_ORIENTATION_TOLERANCE_RAD
            )
        gripper_error = abs(
            float(self.joint_positions["right_arm_eef_gripper_joint"]) - self.gripper_target
        )
        gripper_converged = self.state != "OPEN" or gripper_error < 0.06
        return slide_error < 0.02 and arm_converged and gripper_converged

    def slew_commands(self) -> None:
        arm_step = 1.0 * 0.02
        slide_step = 0.20 * 0.02
        gripper_step = 1.0 * 0.02
        self.slide_command += float(np.clip(
            self.slide_target - self.slide_command, -slide_step, slide_step
        ))
        self.arm_command += np.clip(
            self.arm_target - self.arm_command, -arm_step, arm_step
        )
        self.gripper_command += float(np.clip(
            self.gripper_target - self.gripper_command, -gripper_step, gripper_step
        ))

    def publish_commands(self) -> None:
        self.lock_publisher.publish(Bool(data=True))
        self.head_publisher.publish(Float64MultiArray(
            data=[GRASP_HEAD_PAN_RAD, GRASP_HEAD_TILT_RAD]
        ))
        if not self.initialized:
            return
        self.slew_commands()
        self.spine_publisher.publish(Float64MultiArray(data=[self.slide_command]))
        self.right_arm_publisher.publish(Float64MultiArray(
            data=[float(value) for value in self.arm_command] + [self.gripper_command]
        ))

    def release_lock(self) -> None:
        self.lock_publisher.publish(Bool(data=False))

    def tick(self) -> None:
        self.publish_commands()
        if self.finished:
            return
        if not self.initialized and not self.initialize_commands():
            return
        if self.state in {"FEED", "PRECLOSE_CHECK"} and self.displacement_guard.displaced:
            self.finish("UNCERTAIN", "OBSERVATION_UNCERTAIN_WORLD_FRAME_JUMP")
            return
        if time.monotonic() - self.state_started > self.state_timeout_sec:
            reason = (
                "PRECLOSE_ALIGNMENT_UNCERTAIN"
                if self.state == "PRECLOSE_CHECK"
                else "OBSERVATION_UNCERTAIN_INSUFFICIENT_STABLE_WINDOW"
                if self.state in {"BASELINE_EVIDENCE", "PREGRASP"}
                else "FEED_OBJECT_EVIDENCE_UNCERTAIN"
                if self.state in {"PREGRASP", "FEED"}
                and self.last_feed_guard_status is not None
                and self.last_feed_guard_status.status is ObjectDisplacementStatus.UNCERTAIN
                else f"STATE_TIMEOUT_{self.state}"
            )
            self.finish("UNCERTAIN", reason)
            return
        if self.state == "WAIT_POSTURE":
            if not grasp_posture_converged(self.joint_positions):
                return
            self.reset_target_evidence()
            self.enter_state("WAIT_ADMISSION")
        elif self.state == "WAIT_ADMISSION":
            if not self.ready():
                return
            self.ik_payload = self.validate_ik()
            if not self.ik_payload["admitted"]:
                self.finish("UNCERTAIN", self.ik_payload["reason"])
                return
            self.waypoint_commands = [
                np.asarray(waypoint["joint_positions"][1:7], dtype=float)
                for waypoint in self.ik_payload["waypoints"]
            ]
            self.trajectory_spine_height = float(
                self.ik_payload["selected_spine_height_m"]
            )
            self.initial_object_world = np.asarray(
                self.ik_payload["target"]["object_world_pose"], dtype=float
            )
            self.last_object_world = self.initial_object_world.copy()
            self.last_object_timestamp = float(self.ik_payload["target"]["timestamp"])
            self.displacement_guard.arm(
                self.initial_object_world,
                timestamp=self.last_object_timestamp,
            )
            self.slide_target = self.trajectory_spine_height
            self.gripper_target = 1.0
            self.enter_state("BASELINE_EVIDENCE")
        elif self.state == "BASELINE_EVIDENCE":
            if len(self.baseline_observations) >= self.slot_displacement_estimator.minimum_stable_samples:
                self.enter_state("OPEN")
        elif self.state == "OPEN" and self.motion_converged():
            self.arm_target = self.waypoint_commands[0]
            self.enter_state("PREGRASP", keyframe="pregrasp.png")
        elif self.state == "PREGRASP" and self.motion_converged():
            if len(self.post_pregrasp_observations) < self.slot_displacement_estimator.minimum_stable_samples:
                return
            self.slot_displacement_result = self.slot_displacement_estimator.evaluate(
                self.baseline_observations, self.post_pregrasp_observations
            )
            if self.slot_displacement_result.classification is DisplacementClassification.CONFIRMED_DISPLACEMENT:
                self.finish("UNCERTAIN", "OBJECT_DISPLACED_DURING_PREGRASP")
                return
            if self.slot_displacement_result.classification is DisplacementClassification.OBSERVATION_UNCERTAIN:
                self.finish("UNCERTAIN", self.slot_displacement_result.reason)
                return
            if not self.feed_evidence_stable():
                return
            alignment, context = self.current_planned_final_alignment()
            self.pregrasp_alignment = alignment
            if alignment.status is PreCloseAlignmentStatus.UNCERTAIN:
                return
            if not self.save_pregrasp_review(alignment, context):
                return
            if alignment.status is PreCloseAlignmentStatus.MISALIGNED:
                self.finish("UNCERTAIN", "PREGRASP_PREDICTED_FINAL_MISALIGNED")
                return
            if self.stop_after_pregrasp:
                self.pregrasp_review_ready = True
                self.finish("NOT_RUN", "PREGRASP_REVIEW_READY")
                return
            if not pregrasp_approval_matches_current(
                self.approved_pregrasp_review,
                self.latest_pregrasp_review,
            ):
                self.finish(
                    "UNCERTAIN",
                    "PREGRASP_REVIEW_APPROVAL_REQUIRED_OR_MISMATCH",
                )
                return
            self.record_feed_step(0)
            self.waypoint_index = 1
            self.arm_target = self.waypoint_commands[self.waypoint_index]
            self.enter_state("FEED")
        elif self.state == "FEED" and self.motion_converged():
            if not self.feed_evidence_stable():
                return
            self.record_feed_step(self.waypoint_index)
            self.waypoint_index += 1
            if self.waypoint_index >= len(self.waypoint_commands):
                self.enter_state("PRECLOSE_CHECK")
            else:
                self.arm_target = self.waypoint_commands[self.waypoint_index]
                self.state_started = time.monotonic()
        elif self.state == "PRECLOSE_CHECK" and self.motion_converged():
            alignment, context = self.current_preclose_alignment()
            self.preclose_alignment = alignment
            if alignment.status is PreCloseAlignmentStatus.MISALIGNED:
                self.save_preclose_overlay(alignment, context)
                self.finish("UNCERTAIN", "PRECLOSE_MISALIGNED")
                return
            if alignment.status is PreCloseAlignmentStatus.UNCERTAIN:
                return
            now = self.latest_image_timestamp
            displacement = self.displacement_guard.status(
                now=float(now) if now is not None else math.nan
            )
            if displacement.status is not ObjectDisplacementStatus.STABLE:
                self.finish("UNCERTAIN", displacement.reason)
                return
            if not self.save_preclose_overlay(alignment, context):
                return
            self.gripper_target = GRIPPER_CLOSED_POSITION
            self.close_command_sent = True
            self.enter_state("CLOSE", keyframe="close.png")
        elif (
            self.state == "CLOSE"
            and time.monotonic() - self.state_started >= GRIPPER_SETTLE_TIME_SEC
        ):
            self.slide_target = self.trajectory_spine_height - 0.05
            self.enter_state("LIFT", keyframe="lift_start.png")
        elif self.state == "LIFT" and self.motion_converged():
            self.arm_target = self.waypoint_commands[0]
            self.enter_state("RETREAT", keyframe="lift_end.png")
        elif self.state == "RETREAT" and self.motion_converged():
            self.enter_state("CARRY_CHECK", keyframe="retreat.png")
        elif self.state == "CARRY_CHECK" and time.monotonic() - self.state_started >= 2.0:
            self.pending_keyframe = "carry_check.png"
            self.evaluate_outcome()

    def evidence_state(self):
        mapping = {
            "BASELINE_EVIDENCE": EvidenceManipulationState.BASELINE_EVIDENCE,
            "PREGRASP": EvidenceManipulationState.PREGRASP,
            "FEED": EvidenceManipulationState.PREGRASP,
            "PRECLOSE_CHECK": EvidenceManipulationState.PREGRASP,
            "CLOSE": EvidenceManipulationState.CLOSE,
            "LIFT": EvidenceManipulationState.LIFT,
            "RETREAT": EvidenceManipulationState.RETREAT,
            "CARRY_CHECK": EvidenceManipulationState.CARRY_CHECK,
        }
        return mapping.get(self.state)

    def ee_footprint_transform_from_state(self, joint_positions) -> np.ndarray:
        measured_arm = np.asarray([
            joint_positions[f"right_arm_joint{index}"] for index in range(1, 7)
        ])
        measured_slide = float(joint_positions["slide_joint"])
        _, transform = self._live_kdl.forward_kinematics(
            np.concatenate([[measured_slide], measured_arm]), index="right"
        )
        return transform

    def ee_world_transform_from_state(self, base_xy, base_yaw, joint_positions) -> np.ndarray:
        return footprint_transform_to_world(
            self.ee_footprint_transform_from_state(joint_positions), base_xy, base_yaw
        )

    def ee_world_from_state(self, base_xy, base_yaw, joint_positions) -> np.ndarray:
        return self.ee_world_transform_from_state(
            base_xy, base_yaw, joint_positions
        )[:3, 3]

    def ee_world(self) -> np.ndarray:
        return self.ee_world_from_state(self.base_xy, self.base_yaw, self.joint_positions)

    def camera_to_world_from_state(self, base_xy, base_yaw, joint_positions) -> np.ndarray:
        quaternion = [math.cos(base_yaw * 0.5), 0.0, 0.0, math.sin(base_yaw * 0.5)]
        self.camera_fk.set_base_pose([base_xy[0], base_xy[1], 0.0], quaternion)
        self.camera_fk.set_slide_joint(float(joint_positions["slide_joint"]))
        self.camera_fk.set_head_joints([
            float(joint_positions["head_yaw_joint"]),
            float(joint_positions["head_pitch_joint"]),
        ])
        position, camera_quaternion = self.camera_fk.get_head_camera_pose()
        transform = np.eye(4)
        transform[:3, 3] = position
        transform[:3, :3] = Rotation.from_quat([
            camera_quaternion[1], camera_quaternion[2], camera_quaternion[3],
            camera_quaternion[0],
        ]).as_matrix()
        return transform

    @property
    def _live_kdl(self):
        if not hasattr(self, "_kdl_instance"):
            from kinematics.mmk2_kdl import MMK2Kdl
            self._kdl_instance = MMK2Kdl()
        return self._kdl_instance

    def record_detection_message(self, msg) -> None:
        state = self.evidence_state()
        if state is None or self.joint_positions is None or self.base_xy is None:
            return
        timestamp = self.stamp_sec(msg.header.stamp)
        public_state = self.time_aligned_public_state(timestamp)
        if public_state is None:
            return
        candidates = []
        for detection in msg.detections:
            if not detection.results:
                continue
            hypothesis = detection.results[0]
            if hypothesis.hypothesis.class_id != "kele":
                continue
            position = hypothesis.pose.pose.position
            world = np.asarray([position.x, position.y, position.z], dtype=float)
            reference = self.last_object_world if self.last_object_world is not None else self.initial_object_world
            candidates.append((float(np.linalg.norm(world - reference)), detection, world))
        detection_evidence = None
        object_world = None
        object_timestamp = None
        object_camera = None
        depth_timestamp = joint_timestamp = odom_timestamp = None
        maximum_sync_error = math.inf
        observation_quality = None
        marker_record = None
        if candidates:
            _, detection, object_world = min(candidates, key=lambda value: value[0])
            if np.linalg.norm(object_world - self.last_object_world) <= 0.35:
                self.last_object_world = object_world.copy()
                self.last_object_timestamp = timestamp
                hypothesis = detection.results[0]
                half_width = float(detection.bbox.size.x) * 0.5
                half_height = float(detection.bbox.size.y) * 0.5
                center = detection.bbox.center.position
                detection_evidence = GraspDetectionEvidence(
                    "kele",
                    float(hypothesis.hypothesis.score),
                    (
                        float(center.x) - half_width,
                        float(center.y) - half_height,
                        float(center.x) + half_width,
                        float(center.y) + half_height,
                    ),
                )
                self.last_detection_bbox = detection_evidence.bbox
                object_timestamp = timestamp
                quality_payload = self.latest_observation_quality
                if (
                    isinstance(quality_payload, dict)
                    and quality_payload.get("class") == "kele"
                    and abs(float(quality_payload.get("timestamp", math.inf)) - timestamp) <= 0.10
                ):
                    try:
                        object_camera = tuple(map(float, quality_payload["object_camera_pose"]))
                        depth_timestamp = float(quality_payload["depth_timestamp"])
                        joint_timestamp = float(quality_payload["joint_timestamp"])
                        odom_timestamp = float(quality_payload["odom_timestamp"])
                        maximum_sync_error = float(quality_payload["maximum_sync_error_sec"])
                        observation_quality = ObservationQuality(
                            detection_confidence=float(quality_payload.get("confidence", 0.0)),
                            valid_depth_ratio=float(quality_payload.get("depth", {}).get("valid_ratio", 0.0)),
                            depth_mad=float(quality_payload.get("depth", {}).get("mad_m", math.inf)),
                            bbox_truncation=float(quality_payload.get("bbox_truncation", 1.0)),
                            occlusion_indicator=bool(quality_payload.get("occlusion_indicator", False)),
                            marker_stability=True,
                            timestamp_alignment=maximum_sync_error,
                        )
                    except (KeyError, TypeError, ValueError):
                        object_camera = None
                        observation_quality = None
                marker_id = int(self.ik_payload["target"]["aruco_id"])
                marker_record = min(
                    (item for item in self.marker_public_history if item["marker_id"] == marker_id),
                    key=lambda item: abs(float(item["timestamp"]) - timestamp),
                    default=None,
                )
                if (
                    marker_record is not None
                    and observation_quality is not None
                    and abs(float(marker_record["timestamp"]) - timestamp) <= 0.10
                ):
                    marker_world = tuple(map(float, marker_record["world_pose"]))
                    marker_camera = marker_record.get("camera_pose")
                    marker_timestamp = float(marker_record["timestamp"])
                    marker_stable = bool(marker_record.get("stable", False))
                    if observation_quality is not None:
                        observation_quality = ObservationQuality(
                            detection_confidence=observation_quality.detection_confidence,
                            valid_depth_ratio=observation_quality.valid_depth_ratio,
                            depth_mad=observation_quality.depth_mad,
                            bbox_truncation=observation_quality.bbox_truncation,
                            occlusion_indicator=observation_quality.occlusion_indicator,
                            marker_stability=marker_stable,
                            timestamp_alignment=max(
                                observation_quality.timestamp_alignment,
                                abs(timestamp - marker_timestamp),
                            ),
                        )
                    try:
                        slot_observation = SlotRelativeObservation(
                            timestamp=timestamp,
                            object_world_pose=tuple(map(float, object_world)),
                            marker_world_pose=marker_world,
                            object_camera_pose=object_camera,
                            marker_camera_pose=marker_camera,
                            marker_timestamp=marker_timestamp,
                            quality=observation_quality,
                        )
                        if self.state == "BASELINE_EVIDENCE":
                            self.baseline_observations.append(slot_observation)
                        elif self.state in {"PREGRASP", "FEED", "PRECLOSE_CHECK"}:
                            self.post_pregrasp_observations.append(slot_observation)
                    except (TypeError, ValueError):
                        pass
                if self.state in {"PREGRASP", "FEED", "PRECLOSE_CHECK"}:
                    self.displacement_guard.observe(object_world, timestamp=timestamp)
            else:
                object_world = None
        try:
            self.recorder.record(GraspEvidenceSample(
                timestamp=timestamp,
                camera_timestamp=timestamp,
                object_timestamp=object_timestamp,
                ee_timestamp=public_state["joint_stamp"],
                detection=detection_evidence,
                object_world_pose=None if object_world is None else tuple(map(float, object_world)),
                ee_world_pose=tuple(map(float, self.ee_world_from_state(
                    public_state["base_xy"],
                    public_state["base_yaw"],
                    public_state["joint_positions"],
                ))),
                gripper_position=float(public_state["joint_positions"]["right_arm_eef_gripper_joint"]),
                aruco_id=int(self.ik_payload["target"]["aruco_id"]),
                slot_world_pose=tuple(map(float, self.ik_payload["target"]["marker_world_pose"])),
                robot_odom=(
                    float(public_state["base_xy"][0]),
                    float(public_state["base_xy"][1]),
                    float(public_state["base_yaw"]),
                ),
                manipulation_state=state,
                depth_timestamp=depth_timestamp,
                joint_timestamp=joint_timestamp,
                odom_timestamp=odom_timestamp,
                marker_timestamp=(
                    None if marker_record is None else float(marker_record["timestamp"])
                ),
                fk_timestamp=joint_timestamp,
                object_camera_pose=object_camera,
                marker_camera_pose=(
                    None if marker_record is None else marker_record.get("camera_pose")
                ),
                marker_world_pose=(
                    None if marker_record is None else tuple(map(float, marker_record["world_pose"]))
                ),
                slot_relative_pose=(
                    None if marker_record is None else tuple(map(float, object_world - np.asarray(marker_record["world_pose"], dtype=float)))
                ),
                observation_quality=observation_quality,
            ))
        except ValueError as exc:
            self.get_logger().warning(f"skip grasp evidence sample: {exc}")

    def current_preclose_alignment(self):
        context = None
        if (
            self.last_object_world is not None
            and self.last_object_timestamp is not None
            and self.latest_image_timestamp is not None
        ):
            public_state = self.time_aligned_public_state(self.last_object_timestamp)
            if public_state is not None:
                object_footprint = calibrated_grasp_center(
                    self.world_to_footprint_at(
                        self.last_object_world,
                        public_state["base_xy"],
                        public_state["base_yaw"],
                    )
                )
                ee_transform = self.ee_footprint_transform_from_state(
                    public_state["joint_positions"]
                )
                result = self.alignment_check.evaluate(
                    object_center=object_footprint,
                    ee_transform=ee_transform,
                    object_timestamp=self.last_object_timestamp,
                    evidence_timestamp=self.latest_image_timestamp,
                )
                context = {
                    "object_footprint": object_footprint,
                    "ee_transform": ee_transform,
                    "public_state": public_state,
                }
                return result, context
        result = self.alignment_check.evaluate(
            object_center=None,
            ee_transform=None,
            object_timestamp=self.last_object_timestamp,
            evidence_timestamp=(
                float(self.latest_image_timestamp)
                if self.latest_image_timestamp is not None else math.nan
            ),
        )
        return result, context

    def current_planned_final_alignment(self):
        context = None
        if (
            self.ik_payload is not None
            and self.last_object_world is not None
            and self.last_object_timestamp is not None
            and self.latest_image_timestamp is not None
        ):
            public_state = self.time_aligned_public_state(self.last_object_timestamp)
            if public_state is not None:
                object_footprint = calibrated_grasp_center(
                    self.world_to_footprint_at(
                        self.last_object_world,
                        public_state["base_xy"],
                        public_state["base_yaw"],
                    )
                )
                final_waypoint = self.ik_payload["waypoints"][-1]
                planned_ee_transform = planned_ee_transform_from_waypoint(
                    final_waypoint
                )
                result = self.alignment_check.evaluate(
                    object_center=object_footprint,
                    ee_transform=planned_ee_transform,
                    object_timestamp=self.last_object_timestamp,
                    evidence_timestamp=self.latest_image_timestamp,
                )
                context = {
                    "object_footprint": object_footprint,
                    "ee_transform": planned_ee_transform,
                    "public_state": public_state,
                }
                return result, context
        result = self.alignment_check.evaluate(
            object_center=None,
            ee_transform=None,
            object_timestamp=self.last_object_timestamp,
            evidence_timestamp=(
                float(self.latest_image_timestamp)
                if self.latest_image_timestamp is not None else math.nan
            ),
        )
        return result, context

    def feed_evidence_stable(self) -> bool:
        now = (
            float(self.latest_image_timestamp)
            if self.latest_image_timestamp is not None else math.nan
        )
        self.last_feed_guard_status = self.displacement_guard.status(now=now)
        if self.last_feed_guard_status.status is ObjectDisplacementStatus.DISPLACED:
            self.finish("UNCERTAIN", self.last_feed_guard_status.reason)
            return False
        return self.last_feed_guard_status.status is ObjectDisplacementStatus.STABLE

    def record_feed_step(self, waypoint_index: int) -> None:
        alignment, _ = self.current_preclose_alignment()
        waypoint = self.ik_payload["waypoints"][waypoint_index]
        self.feed_trajectory.append({
            "step": waypoint_index + 1,
            "forward_offset_m": float(waypoint["forward_offset_m"]),
            "ee_world_pose": list(map(float, self.ee_world())),
            "predicted_grasp_center": (
                None if alignment.predicted_grasp_center is None
                else list(alignment.predicted_grasp_center)
            ),
            "object_pose": (
                None if alignment.object_center is None else list(alignment.object_center)
            ),
            "lateral_error_m": alignment.lateral_error_m,
            "forward_error_m": alignment.depth_error_m,
            "vertical_error_m": alignment.height_error_m,
            "alignment_status": alignment.status.value,
            "alignment_reason": alignment.reason,
            "maximum_object_displacement_m": (
                self.displacement_guard.maximum_observed_displacement_m
            ),
        })

    def save_preclose_overlay(self, alignment, context) -> bool:
        if (
            context is None
            or self.latest_image is None
            or self.camera_matrix is None
            or self.last_detection_bbox is None
        ):
            return False
        public_state = context["public_state"]
        ee_transform = context["ee_transform"]
        object_footprint = context["object_footprint"]
        predicted = self.gripper_geometry.grasp_center_from_ee(ee_transform)
        left_finger, right_finger = self.gripper_geometry.finger_inner_positions(
            ee_transform
        )
        base_to_world = footprint_transform_to_world(
            np.eye(4), public_state["base_xy"], public_state["base_yaw"]
        )

        def point_to_world(point):
            return (base_to_world @ np.asarray([*point, 1.0], dtype=float))[:3]

        camera_to_world = self.camera_to_world_from_state(
            public_state["base_xy"],
            public_state["base_yaw"],
            public_state["joint_positions"],
        )
        points = {
            "object": project_world_point(
                point_to_world(object_footprint), camera_to_world, self.camera_matrix
            ),
            "grasp": project_world_point(
                point_to_world(predicted), camera_to_world, self.camera_matrix
            ),
            "left": project_world_point(
                point_to_world(left_finger), camera_to_world, self.camera_matrix
            ),
            "right": project_world_point(
                point_to_world(right_finger), camera_to_world, self.camera_matrix
            ),
        }
        if any(point is None for point in points.values()):
            return False
        overlay = self.latest_image.copy()
        x0, y0, x1, y1 = self.last_detection_bbox
        bbox_center = (int(round((x0 + x1) * 0.5)), int(round((y0 + y1) * 0.5)))
        cv2.drawMarker(overlay, bbox_center, (0, 255, 0), cv2.MARKER_CROSS, 18, 2)
        cv2.circle(overlay, points["object"], 7, (0, 255, 255), 2)
        cv2.circle(overlay, points["grasp"], 7, (255, 255, 0), 2)
        cv2.circle(overlay, points["left"], 6, (255, 0, 255), 2)
        cv2.circle(overlay, points["right"], 6, (255, 0, 255), 2)
        cv2.line(overlay, points["left"], points["right"], (255, 0, 255), 2)
        lines = [
            f"PreCloseAlignment={alignment.status.value}",
            f"depth={alignment.depth_error_m:+.3f}m lateral={alignment.lateral_error_m:+.3f}m",
            f"height={alignment.height_error_m:+.3f}m displacement={self.displacement_guard.maximum_observed_displacement_m:.3f}m",
            "green=bbox yellow=object cyan=grasp magenta=finger inner edges",
        ]
        color = (
            (0, 220, 0)
            if alignment.status is PreCloseAlignmentStatus.ALIGNED else (0, 0, 255)
        )
        for index, line in enumerate(lines):
            cv2.putText(
                overlay, line, (12, 24 + index * 22), cv2.FONT_HERSHEY_SIMPLEX,
                0.52, color, 2,
            )
        path = self.output_dir / "preclose_alignment_overlay.png"
        if not cv2.imwrite(str(path), overlay):
            return False
        self.preclose_overlay_path = str(path)
        return True

    def save_pregrasp_review(self, alignment, context) -> bool:
        if (
            context is None
            or self.latest_image is None
            or self.camera_matrix is None
            or self.last_detection_bbox is None
            or self.ik_payload is None
            or self.last_object_world is None
            or self.last_object_timestamp is None
        ):
            return False
        marker_id = int(self.ik_payload["target"]["aruco_id"])
        marker = self.latest_marker_pixels.get(marker_id)
        if (
            marker is None
            or abs(float(marker["timestamp"]) - self.last_object_timestamp)
            > self.projector.maximum_timestamp_skew_sec
        ):
            return False
        public_state = context["public_state"]
        ee_transform = context["ee_transform"]
        object_footprint = context["object_footprint"]
        predicted = self.gripper_geometry.grasp_center_from_ee(ee_transform)
        left_finger, right_finger = self.gripper_geometry.finger_inner_positions(
            ee_transform
        )
        base_to_world = footprint_transform_to_world(
            np.eye(4), public_state["base_xy"], public_state["base_yaw"]
        )

        def point_to_world(point):
            return (base_to_world @ np.asarray([*point, 1.0], dtype=float))[:3]

        camera_to_world = self.camera_to_world_from_state(
            public_state["base_xy"],
            public_state["base_yaw"],
            public_state["joint_positions"],
        )
        points = {
            "object": project_world_point(
                point_to_world(object_footprint), camera_to_world, self.camera_matrix
            ),
            "grasp": project_world_point(
                point_to_world(predicted), camera_to_world, self.camera_matrix
            ),
            "left": project_world_point(
                point_to_world(left_finger), camera_to_world, self.camera_matrix
            ),
            "right": project_world_point(
                point_to_world(right_finger), camera_to_world, self.camera_matrix
            ),
        }
        if any(point is None for point in points.values()):
            return False
        overlay = self.latest_image.copy()
        x0, y0, x1, y1 = self.last_detection_bbox
        cv2.rectangle(
            overlay,
            (int(round(x0)), int(round(y0))),
            (int(round(x1)), int(round(y1))),
            (0, 255, 0),
            2,
        )
        bbox_center = (int(round((x0 + x1) * 0.5)), int(round((y0 + y1) * 0.5)))
        cv2.drawMarker(overlay, bbox_center, (0, 255, 0), cv2.MARKER_CROSS, 18, 2)
        cv2.circle(overlay, points["object"], 7, (0, 255, 255), 2)
        cv2.circle(overlay, points["grasp"], 7, (255, 255, 0), 2)
        cv2.circle(overlay, points["left"], 6, (255, 0, 255), 2)
        cv2.circle(overlay, points["right"], 6, (255, 0, 255), 2)
        cv2.line(overlay, points["left"], points["right"], (255, 0, 255), 2)
        marker_points = np.rint(np.asarray(marker["corners"], dtype=float)).astype(
            np.int32
        ).reshape(-1, 1, 2)
        cv2.polylines(overlay, [marker_points], True, (255, 128, 0), 2)
        marker_label_point = tuple(int(value) for value in marker_points[0, 0])
        cv2.putText(
            overlay,
            f"aruco={marker_id} slot={self.ik_payload['target']['slot']}",
            marker_label_point,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 128, 0),
            2,
        )
        lines = [
            f"PredictedFinalAlignment={alignment.status.value}",
            f"depth={alignment.depth_error_m:+.3f}m lateral={alignment.lateral_error_m:+.3f}m",
            f"height={alignment.height_error_m:+.3f}m displacement={self.displacement_guard.maximum_observed_displacement_m:.3f}m",
            "green=bbox yellow=object cyan=grasp magenta=finger inner edges",
        ]
        color = (
            (0, 220, 0)
            if alignment.status is PreCloseAlignmentStatus.ALIGNED else (0, 0, 255)
        )
        for index, line in enumerate(lines):
            cv2.putText(
                overlay,
                line,
                (12, 24 + index * 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                color,
                2,
            )
        overlay_path = self.output_dir / "pregrasp_overlay.png"
        if not cv2.imwrite(str(overlay_path), overlay):
            return False
        evidence_age = float(self.latest_image_timestamp) - self.last_object_timestamp
        review = {
            "stage": "PREGRASP_REVIEW",
            "review_status": "READY",
            "alignment_status": alignment.status.value,
            "alignment_reason": alignment.reason,
            "forward_error_m": alignment.depth_error_m,
            "lateral_error_m": alignment.lateral_error_m,
            "vertical_error_m": alignment.height_error_m,
            "object_world_pose": list(map(float, self.last_object_world)),
            "object_center_footprint": list(map(float, object_footprint)),
            "predicted_grasp_center_footprint": list(map(float, predicted)),
            "predicted_left_finger_inner_footprint": list(map(float, left_finger)),
            "predicted_right_finger_inner_footprint": list(map(float, right_finger)),
            "planned_final_ee_footprint": ee_transform.tolist(),
            "measured_pregrasp_ee_world_pose": list(map(float, self.ee_world())),
            "tool_orientation": self.gripper_geometry.rotation_matrix.tolist(),
            "kele_bbox": list(map(float, self.last_detection_bbox)),
            "kele_bbox_center": list(map(float, bbox_center)),
            "aruco_id": marker_id,
            "aruco_corners": marker["corners"],
            "slot": self.ik_payload["target"]["slot"],
            "slot_projection_distance_m": self.ik_payload["target"][
                "projection_distance_m"
            ],
            "object_timestamp": self.last_object_timestamp,
            "image_timestamp": float(self.latest_image_timestamp),
            "evidence_age_sec": evidence_age,
            "object_displacement_status": self.last_feed_guard_status.status.value,
            "maximum_object_displacement_m": (
                self.displacement_guard.maximum_observed_displacement_m
            ),
            "maximum_allowed_displacement_m": (
                self.displacement_guard.maximum_displacement_m
            ),
            "overlay": str(overlay_path),
        }
        review_path = self.output_dir / "pregrasp.json"
        review_path.write_text(json.dumps(review, indent=2), encoding="utf-8")
        self.pregrasp_overlay_path = str(overlay_path)
        self.pregrasp_review_path = str(review_path)
        self.latest_pregrasp_review = review
        return True

    def image_cb(self, msg: Image) -> None:
        image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        timestamp = self.stamp_sec(msg.header.stamp)
        self.latest_image = image.copy()
        self.latest_image_timestamp = timestamp
        if self.pending_keyframe is None or self.ik_payload is None:
            return
        ee = self.ee_world() if self.joint_positions is not None else np.full(3, np.nan)
        target = self.ik_payload["target"]
        lines = [
            f"state={self.state} t={timestamp:.3f}",
            f"aruco={target['aruco_id']} slot={target['slot']}",
            f"object={np.round(self.last_object_world, 3)}",
            f"ee={np.round(ee, 3)}",
        ]
        for index, line in enumerate(lines):
            cv2.putText(
                image, line, (12, 24 + index * 22), cv2.FONT_HERSHEY_SIMPLEX,
                0.55, (0, 255, 255), 2,
            )
        cv2.imwrite(str(self.output_dir / self.pending_keyframe), image)
        self.pending_keyframe = None

    def evaluate_outcome(self) -> None:
        follow = self.follow_analyzer.evaluate(self.recorder.object_follow_samples())
        measured_gripper = float(self.joint_positions["right_arm_eef_gripper_joint"])
        nonzero_gap = measured_gripper > 0.12
        post_grasp_states = {
            EvidenceManipulationState.LIFT,
            EvidenceManipulationState.RETREAT,
            EvidenceManipulationState.CARRY_CHECK,
        }
        visible_samples = [
            sample for sample in self.recorder.samples
            if sample.object_world_pose is not None
            and sample.manipulation_state in post_grasp_states
        ]
        final_sample = visible_samples[-1] if visible_samples else None
        object_near_gripper = None
        object_remaining = None
        object_lifted = None
        if final_sample is not None:
            object_near_gripper = math.dist(
                final_sample.object_world_pose, final_sample.ee_world_pose
            ) <= 0.18
            object_remaining = math.dist(
                final_sample.object_world_pose, tuple(map(float, self.initial_object_world))
            ) <= 0.08
            lift_samples = visible_samples
            if len(lift_samples) >= 2:
                object_lifted = (
                    lift_samples[-1].object_world_pose[2]
                    - lift_samples[0].object_world_pose[2]
                ) >= 0.025
        follow_value = follow.confirmed if follow.reason != "INSUFFICIENT_FOLLOW_SAMPLES" else None
        carry = self.carry_monitor.evaluate(CarryEvidence(
            gripper_gap_valid=nonzero_gap,
            object_near_gripper=object_near_gripper,
            object_follow_confirmed=follow_value,
            object_in_source_slot=object_remaining,
            dropped_observed=False,
        ))
        verification = self.grasp_verifier.evaluate(GraspEvidence(
            gripper_position=measured_gripper,
            close_command_sent=self.close_command_sent,
            nonzero_gripper_gap=nonzero_gap,
            source_slot_empty=None,
            object_lifted=object_lifted,
            held_after_lift=carry_status_to_held_after_lift(carry.status),
            pregrasp_target_confirmed=True,
            object_follow_confirmed=follow_value,
            object_near_gripper=object_near_gripper,
            object_remaining_in_slot=object_remaining,
        ))
        self.outcome = {
            "grasp_verification": verification.status.value,
            "grasp_reason": verification.reason,
            "carry_status": carry.status.value,
            "carry_reason": carry.reason,
            "object_follow": asdict(follow),
            "measured_gripper_position": measured_gripper,
            "nonzero_gripper_gap": nonzero_gap,
            "object_near_gripper": object_near_gripper,
            "object_remaining_in_slot": object_remaining,
            "object_lifted": object_lifted,
        }
        self.finish(verification.status.value, verification.reason)

    def finish(self, status: str, reason: str) -> None:
        if self.finished:
            return
        self.finished = True
        if self.outcome is None:
            self.outcome = {
                "grasp_verification": status,
                "grasp_reason": reason,
                "carry_status": CarryStatus.UNCERTAIN.value,
            }
        payload = {
            "outcome": self.outcome,
            "ik_admission": self.ik_payload,
            "gripper_geometry": {
                "ee_to_grasp_center": self.gripper_geometry.ee_to_grasp_center.tolist(),
                "finger_length": self.gripper_geometry.finger_length,
                "finger_inner_offset": self.gripper_geometry.finger_inner_offset,
                "effective_grasp_width": self.gripper_geometry.effective_grasp_width,
                "tool_orientation": self.gripper_geometry.rotation_matrix.tolist(),
            },
            "feed_trajectory": self.feed_trajectory,
            "preclose_alignment": (
                None if self.preclose_alignment is None else asdict(self.preclose_alignment)
            ),
            "preclose_overlay": self.preclose_overlay_path,
            "pregrasp_alignment": (
                None if self.pregrasp_alignment is None else asdict(self.pregrasp_alignment)
            ),
            "pregrasp_overlay": self.pregrasp_overlay_path,
            "pregrasp_review": self.pregrasp_review_path,
            "object_displacement_guard": {
                "displaced": self.displacement_guard.displaced,
                "maximum_observed_displacement_m": (
                    self.displacement_guard.maximum_observed_displacement_m
                ),
                "maximum_allowed_displacement_m": (
                    self.displacement_guard.maximum_displacement_m
                ),
            },
            "slot_relative_displacement": (
                None if self.slot_displacement_result is None
                else asdict(self.slot_displacement_result)
            ),
            "baseline_observation_count": len(self.baseline_observations),
            "post_pregrasp_observation_count": len(self.post_pregrasp_observations),
            "samples": [asdict(sample) for sample in self.recorder.samples],
            "safety": {
                "manipulation_lock_published": True,
                "base_desired_command_published_by_grasp_node": False,
            },
        }
        (self.output_dir / "evidence.json").write_text(
            json.dumps(payload, indent=2), encoding="utf-8"
        )
        self.get_logger().info(f"live grasp finished status={status} reason={reason}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--minimum-frames", type=int, default=5)
    parser.add_argument("--state-timeout", type=float, default=18.0)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--overall-timeout", type=float, default=120.0)
    parser.add_argument("--stop-after-pregrasp", action="store_true")
    parser.add_argument("--approved-pregrasp-review", type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = LiveKeleGraspNode(
        minimum_frames=args.minimum_frames,
        output_dir=args.output_dir,
        state_timeout_sec=args.state_timeout,
        stop_after_pregrasp=args.stop_after_pregrasp,
        approved_pregrasp_review=args.approved_pregrasp_review,
    )
    deadline = time.monotonic() + args.overall_timeout
    try:
        while not node.finished and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    except ExternalShutdownException:
        pass
    if not node.finished:
        node.finish("UNCERTAIN", "OVERALL_TIMEOUT")
    for _ in range(5):
        node.publish_commands()
        rclpy.spin_once(node, timeout_sec=0.02)
    for _ in range(5):
        node.release_lock()
        rclpy.spin_once(node, timeout_sec=0.02)
    status = node.outcome["grasp_verification"]
    node.destroy_node()
    rclpy.shutdown()
    if node.pregrasp_review_ready and args.stop_after_pregrasp:
        return
    if status != VerificationStatus.CONFIRMED.value:
        raise SystemExit(f"GRASP_{status}")


if __name__ == "__main__":
    main()
