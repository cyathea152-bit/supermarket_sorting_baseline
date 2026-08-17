"""Time-aligned public-sensor evidence recording for live grasp admission."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from manipulation.visual_evidence import CarryStatus, VisualPoseSample
from manipulation.slot_relative_displacement import ObservationQuality


class EvidenceManipulationState(str, Enum):
    BASELINE_EVIDENCE = "BASELINE_EVIDENCE"
    PREGRASP = "PREGRASP"
    CLOSE = "CLOSE"
    LIFT = "LIFT"
    RETREAT = "RETREAT"
    CARRY_CHECK = "CARRY_CHECK"


@dataclass(frozen=True)
class GraspDetectionEvidence:
    kind: str
    confidence: float
    bbox: tuple[float, float, float, float]

    def __post_init__(self) -> None:
        if not self.kind.strip() or len(self.bbox) != 4:
            raise ValueError("detection evidence requires kind and bbox")
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("detection confidence must be in [0, 1]")
        if any(not math.isfinite(value) for value in self.bbox):
            raise ValueError("detection bbox must be finite")


@dataclass(frozen=True)
class GraspEvidenceSample:
    timestamp: float
    camera_timestamp: float
    object_timestamp: float | None
    ee_timestamp: float
    detection: GraspDetectionEvidence | None
    object_world_pose: tuple[float, float, float] | None
    ee_world_pose: tuple[float, float, float]
    gripper_position: float
    aruco_id: int
    slot_world_pose: tuple[float, float, float]
    robot_odom: tuple[float, float, float]
    manipulation_state: EvidenceManipulationState
    depth_timestamp: float | None = None
    joint_timestamp: float | None = None
    odom_timestamp: float | None = None
    marker_timestamp: float | None = None
    fk_timestamp: float | None = None
    object_camera_pose: tuple[float, float, float] | None = None
    marker_camera_pose: tuple[float, float, float] | None = None
    marker_world_pose: tuple[float, float, float] | None = None
    slot_relative_pose: tuple[float, float, float] | None = None
    observation_quality: ObservationQuality | None = None

    def __post_init__(self) -> None:
        timestamps = (self.timestamp, self.camera_timestamp, self.ee_timestamp)
        if self.object_timestamp is not None:
            timestamps += (self.object_timestamp,)
        optional_timestamps = (
            self.depth_timestamp, self.joint_timestamp, self.odom_timestamp,
            self.marker_timestamp, self.fk_timestamp,
        )
        timestamps += tuple(value for value in optional_timestamps if value is not None)
        if any(not math.isfinite(value) or value < 0.0 for value in timestamps):
            raise ValueError("grasp sample timestamps must be finite and non-negative")
        if self.detection is not None and not isinstance(self.detection, GraspDetectionEvidence):
            raise TypeError("detection must be GraspDetectionEvidence or None")
        if (self.detection is None) != (self.object_world_pose is None):
            raise ValueError("detection and object pose must be present together")
        vectors = (self.ee_world_pose, self.slot_world_pose, self.robot_odom)
        if self.object_world_pose is not None:
            vectors += (self.object_world_pose,)
        optional_vectors = (
            self.object_camera_pose, self.marker_camera_pose,
            self.marker_world_pose, self.slot_relative_pose,
        )
        vectors += tuple(value for value in optional_vectors if value is not None)
        if any(len(vector) != 3 or any(not math.isfinite(value) for value in vector) for vector in vectors):
            raise ValueError("grasp sample poses must be finite XYZ/yaw triples")
        if not math.isfinite(self.gripper_position):
            raise ValueError("gripper position must be finite")
        if type(self.aruco_id) is not int or self.aruco_id not in range(45):
            raise ValueError("ArUco ID must be in [0, 44]")
        if not isinstance(self.manipulation_state, EvidenceManipulationState):
            raise TypeError("manipulation_state is invalid")
        if self.observation_quality is not None and not isinstance(
            self.observation_quality, ObservationQuality
        ):
            raise TypeError("observation_quality must be ObservationQuality or None")


class GraspEvidenceRecorder:
    def __init__(self, *, maximum_timestamp_skew_sec: float = 0.05) -> None:
        if not math.isfinite(maximum_timestamp_skew_sec) or maximum_timestamp_skew_sec <= 0.0:
            raise ValueError("timestamp skew must be finite and positive")
        self.maximum_timestamp_skew_sec = maximum_timestamp_skew_sec
        self._samples: list[GraspEvidenceSample] = []

    @property
    def samples(self) -> tuple[GraspEvidenceSample, ...]:
        return tuple(self._samples)

    def record(self, sample: GraspEvidenceSample) -> None:
        if not isinstance(sample, GraspEvidenceSample):
            raise TypeError("recorder accepts GraspEvidenceSample only")
        timestamps = [sample.timestamp, sample.camera_timestamp, sample.ee_timestamp]
        if sample.object_timestamp is not None:
            timestamps.append(sample.object_timestamp)
        timestamps.extend(value for value in (
            sample.depth_timestamp, sample.joint_timestamp, sample.odom_timestamp,
            sample.marker_timestamp, sample.fk_timestamp,
        ) if value is not None)
        if max(timestamps) - min(timestamps) > self.maximum_timestamp_skew_sec:
            raise ValueError("GRASP_SAMPLE_TIME_MISALIGNED")
        if self._samples and sample.timestamp <= self._samples[-1].timestamp:
            raise ValueError("grasp sample timestamps must increase")
        self._samples.append(sample)

    def object_follow_samples(self) -> tuple[VisualPoseSample, ...]:
        return tuple(
            VisualPoseSample(sample.timestamp, sample.object_world_pose, sample.ee_world_pose)
            for sample in self._samples
            if sample.object_world_pose is not None
            and sample.manipulation_state in {
                EvidenceManipulationState.LIFT,
                EvidenceManipulationState.RETREAT,
                EvidenceManipulationState.CARRY_CHECK,
            }
        )


class OcclusionDecision(str, Enum):
    VISIBLE = "VISIBLE"
    PARTIAL = "PARTIAL"
    UNCERTAIN = "UNCERTAIN"


class OcclusionEvidencePolicy:
    def evaluate(self, *, object_visible: bool, recent_detection_fresh: bool, depth_changed_near_gripper: bool, near_gripper_features: bool, other_validated_strong_evidence: bool = False) -> OcclusionDecision:
        if object_visible:
            return OcclusionDecision.VISIBLE
        if recent_detection_fresh and depth_changed_near_gripper and near_gripper_features:
            return OcclusionDecision.PARTIAL
        if other_validated_strong_evidence:
            return OcclusionDecision.PARTIAL
        return OcclusionDecision.UNCERTAIN


class CarryDecisionGate:
    @staticmethod
    def permits_navigation(status: CarryStatus) -> bool:
        return status is CarryStatus.HELD

    @staticmethod
    def permits_delivery(status: CarryStatus) -> bool:
        return status is CarryStatus.HELD
