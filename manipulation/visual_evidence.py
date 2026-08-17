"""Strong public-sensor evidence for grasp, shelf vacancy, and carry state."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Iterable

import numpy as np


@dataclass(frozen=True)
class PreGraspEvidence:
    target_kind: str
    bbox: tuple[float, float, float, float]
    target_xyz: tuple[float, float, float]
    slot_depth_samples: tuple[float, ...]
    detection_confidence: float
    aruco_id: int
    timestamp: float

    def __post_init__(self) -> None:
        if not self.target_kind.strip() or len(self.bbox) != 4 or len(self.target_xyz) != 3:
            raise ValueError("pregrasp target fields are invalid")
        values = (*self.bbox, *self.target_xyz, *self.slot_depth_samples, self.detection_confidence, self.timestamp)
        if any(not math.isfinite(value) for value in values):
            raise ValueError("pregrasp evidence must be finite")
        if not 0.0 <= self.detection_confidence <= 1.0 or self.aruco_id not in range(45):
            raise ValueError("pregrasp confidence or ArUco ID is invalid")
        if not self.slot_depth_samples:
            raise ValueError("pregrasp requires a stable depth window")


@dataclass(frozen=True)
class VisualPoseSample:
    timestamp: float
    object_xyz: tuple[float, float, float]
    ee_xyz: tuple[float, float, float]

    def __post_init__(self) -> None:
        values = (self.timestamp, *self.object_xyz, *self.ee_xyz)
        if any(not math.isfinite(value) for value in values) or self.timestamp < 0.0:
            raise ValueError("visual pose sample must be finite")


@dataclass(frozen=True)
class ObjectFollowEvidence:
    samples: int
    world_object_motion: float
    world_ee_motion: float
    relative_pose_variation: float
    relative_pose_std: float
    direction_cosine: float
    follow_score: float
    confirmed: bool
    reason: str

    @property
    def matched_sample_count(self) -> int:
        return self.samples

    @property
    def object_motion_distance(self) -> float:
        return self.world_object_motion

    @property
    def ee_motion_distance(self) -> float:
        return self.world_ee_motion

    @property
    def object_follow_score(self) -> float:
        return self.follow_score


class ObjectFollowAnalyzer:
    def __init__(self, *, minimum_samples: int = 4, minimum_ee_motion_m: float = 0.03, maximum_relative_variation_m: float = 0.035, minimum_direction_cosine: float = 0.75, minimum_motion_ratio: float = 0.55) -> None:
        if minimum_samples < 3:
            raise ValueError("minimum_samples must be at least 3")
        if min(minimum_ee_motion_m, maximum_relative_variation_m, minimum_motion_ratio) <= 0.0:
            raise ValueError("object-follow thresholds must be positive")
        self.minimum_samples = minimum_samples
        self.minimum_ee_motion_m = minimum_ee_motion_m
        self.maximum_relative_variation_m = maximum_relative_variation_m
        self.minimum_direction_cosine = minimum_direction_cosine
        self.minimum_motion_ratio = minimum_motion_ratio

    def evaluate(self, samples: Iterable[VisualPoseSample]) -> ObjectFollowEvidence:
        values = tuple(samples)
        if any(not isinstance(sample, VisualPoseSample) for sample in values):
            raise TypeError("object-follow samples must be VisualPoseSample")
        if len(values) < self.minimum_samples:
            return ObjectFollowEvidence(len(values), 0.0, 0.0, math.inf, math.inf, -1.0, 0.0, False, "INSUFFICIENT_FOLLOW_SAMPLES")
        object_xyz = np.asarray([sample.object_xyz for sample in values], dtype=float)
        ee_xyz = np.asarray([sample.ee_xyz for sample in values], dtype=float)
        object_delta = object_xyz[-1] - object_xyz[0]
        ee_delta = ee_xyz[-1] - ee_xyz[0]
        object_motion = float(np.linalg.norm(object_delta))
        ee_motion = float(np.linalg.norm(ee_delta))
        if ee_motion < self.minimum_ee_motion_m:
            return ObjectFollowEvidence(len(values), object_motion, ee_motion, math.inf, math.inf, -1.0, 0.0, False, "EE_MOTION_TOO_SMALL")
        direction_cosine = float(np.dot(object_delta, ee_delta) / max(object_motion * ee_motion, 1e-9))
        relative = object_xyz - ee_xyz
        relative_variation = float(np.max(np.linalg.norm(relative - np.median(relative, axis=0), axis=1)))
        relative_std = float(np.sqrt(np.mean(np.var(relative, axis=0))))
        motion_ratio = object_motion / ee_motion
        direction_score = float(np.clip((direction_cosine + 1.0) * 0.5, 0.0, 1.0))
        relative_score = float(np.clip(1.0 - relative_variation / self.maximum_relative_variation_m, 0.0, 1.0))
        ratio_score = float(np.clip(motion_ratio, 0.0, 1.0))
        follow_score = 0.4 * direction_score + 0.4 * relative_score + 0.2 * ratio_score
        confirmed = object_motion >= self.minimum_motion_ratio * ee_motion and direction_cosine >= self.minimum_direction_cosine and relative_variation <= self.maximum_relative_variation_m
        reason = "OBJECT_FOLLOWS_EE" if confirmed else "OBJECT_NOT_FOLLOWING_EE"
        return ObjectFollowEvidence(len(values), object_motion, ee_motion, relative_variation, relative_std, direction_cosine, follow_score, confirmed, reason)


@dataclass(frozen=True)
class ShelfVacancyEvidence:
    target_absent: bool
    depth_before_m: float
    depth_after_m: float
    depth_change_m: float
    marker_stable: bool
    stable_frames: int
    vacancy_score: float
    confirmed: bool


class ShelfVacancyAnalyzer:
    def __init__(self, *, minimum_depth_change_m: float = 0.04, minimum_stable_frames: int = 3) -> None:
        self.minimum_depth_change_m = minimum_depth_change_m
        self.minimum_stable_frames = minimum_stable_frames

    def evaluate(self, *, target_detected_after: bool, depth_before: Iterable[float], depth_after: Iterable[float], marker_stable: bool) -> ShelfVacancyEvidence:
        before = np.asarray(tuple(depth_before), dtype=float)
        after = np.asarray(tuple(depth_after), dtype=float)
        if before.size < self.minimum_stable_frames or after.size < self.minimum_stable_frames:
            return ShelfVacancyEvidence(not target_detected_after, math.nan, math.nan, math.nan, marker_stable, int(min(before.size, after.size)), 0.0, False)
        if not np.all(np.isfinite(before)) or not np.all(np.isfinite(after)):
            raise ValueError("shelf depth evidence must be finite")
        before_median, after_median = float(np.median(before)), float(np.median(after))
        depth_change = abs(after_median - before_median)
        target_absent = not target_detected_after
        score = float(np.clip(depth_change / self.minimum_depth_change_m, 0.0, 1.0))
        confirmed = target_absent and marker_stable and depth_change >= self.minimum_depth_change_m
        return ShelfVacancyEvidence(target_absent, before_median, after_median, depth_change, marker_stable, int(min(before.size, after.size)), score, confirmed)


class CarryStatus(str, Enum):
    HELD = "HELD"
    LOST = "LOST"
    UNCERTAIN = "UNCERTAIN"


@dataclass(frozen=True)
class CarryEvidence:
    gripper_gap_valid: bool | None
    object_near_gripper: bool | None
    object_follow_confirmed: bool | None
    object_in_source_slot: bool | None
    dropped_observed: bool | None


@dataclass(frozen=True)
class CarryMonitorResult:
    status: CarryStatus
    reason: str


class CarryMonitor:
    def evaluate(self, evidence: CarryEvidence) -> CarryMonitorResult:
        if evidence.dropped_observed is True or evidence.object_in_source_slot is True:
            return CarryMonitorResult(CarryStatus.LOST, "OBJECT_LOST_OR_RETURNED_TO_SLOT")
        if evidence.gripper_gap_valid is False or evidence.object_near_gripper is False or evidence.object_follow_confirmed is False:
            return CarryMonitorResult(CarryStatus.LOST, "NEGATIVE_CARRY_EVIDENCE")
        if evidence.gripper_gap_valid is True and evidence.object_near_gripper is True and evidence.object_follow_confirmed is True:
            return CarryMonitorResult(CarryStatus.HELD, "PUBLIC_SENSOR_HOLD_CONFIRMED")
        return CarryMonitorResult(CarryStatus.UNCERTAIN, "CARRY_EVIDENCE_INCOMPLETE")
