"""Per-kind, robust multi-frame product-to-shelf-slot association."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from core.perception import ObjectPose
from semantic_map.object_instance import ObjectInstance, ObjectStatus
from semantic_map.shelf_slot import ShelfSlot


class SlotAssociationStatus(str, Enum):
    CANDIDATE = "CANDIDATE"
    SLOT_CONFIRMED = "SLOT_CONFIRMED"
    GRASPABLE = "GRASPABLE"
    REJECTED = "REJECTED"
    STALE = "STALE"


@dataclass(frozen=True)
class PoseSample:
    pose: ObjectPose
    confidence: float
    projection_valid: bool


@dataclass
class SlotKindBelief:
    slot: ShelfSlot
    kind: str
    samples: list[PoseSample] = field(default_factory=list)
    class_votes: dict[str, int] = field(default_factory=dict)

    def add(self, pose: ObjectPose, confidence: float, projection_valid: bool) -> None:
        self.samples.append(PoseSample(pose, confidence, projection_valid))
        self.class_votes[self.kind] = self.class_votes.get(self.kind, 0) + 1


@dataclass(frozen=True)
class SlotAssociationResult:
    success: bool
    status: SlotAssociationStatus
    slot: ShelfSlot
    kind: str
    pose: ObjectPose | None
    confidence: float
    sample_count: int
    reason: str

    @property
    def graspable(self) -> bool:
        return self.status is SlotAssociationStatus.GRASPABLE


class SlotAssociation:
    """Keep independent XYZ evidence for each ``(slot, kind)`` pair."""

    def __init__(
        self,
        *,
        min_frames: int = 3,
        max_sample_age_sec: float = 1.5,
        max_variance_m2: float = 0.004,
        min_confidence: float = 0.65,
        mad_scale: float = 3.5,
    ) -> None:
        if type(min_frames) is not int or min_frames < 1:
            raise ValueError("min_frames must be a positive integer")
        if not math.isfinite(max_sample_age_sec) or max_sample_age_sec <= 0.0:
            raise ValueError("max_sample_age_sec must be finite and positive")
        if not math.isfinite(max_variance_m2) or max_variance_m2 <= 0.0:
            raise ValueError("max_variance_m2 must be finite and positive")
        if not math.isfinite(min_confidence) or not 0.0 <= min_confidence <= 1.0:
            raise ValueError("min_confidence must be finite and in [0, 1]")
        if not math.isfinite(mad_scale) or mad_scale <= 0.0:
            raise ValueError("mad_scale must be finite and positive")
        self.min_frames = min_frames
        self.max_sample_age_sec = max_sample_age_sec
        self.max_variance_m2 = max_variance_m2
        self.min_confidence = min_confidence
        self.mad_scale = mad_scale
        self._beliefs: dict[tuple[str, str], SlotKindBelief] = {}

    def observe(
        self,
        slot: ShelfSlot,
        kind: str,
        pose: ObjectPose,
        *,
        timestamp: float | None = None,
        confidence: float | None = None,
        projection_valid: bool = True,
    ) -> SlotAssociationResult:
        self._validate_inputs(slot, kind, pose, timestamp, confidence)
        now = pose.timestamp if timestamp is None else float(timestamp)
        sample_confidence = pose.confidence if confidence is None else float(confidence)
        if not projection_valid:
            return SlotAssociationResult(
                False, SlotAssociationStatus.REJECTED, slot, kind, None,
                sample_confidence, 0, "PROJECTION_OUTSIDE_SLOT"
            )
        key = (slot.slot_key, kind)
        belief = self._beliefs.setdefault(key, SlotKindBelief(slot, kind))
        belief.add(pose, sample_confidence, True)
        self._prune(belief, now)
        robust = self._robust_estimate(belief, now)
        if robust is None:
            return SlotAssociationResult(
                True, SlotAssociationStatus.CANDIDATE, slot, kind, None,
                sample_confidence, len(belief.samples), "INSUFFICIENT_STABLE_EVIDENCE"
            )
        result_pose, confidence_value, count = robust
        if count < self.min_frames:
            return SlotAssociationResult(
                True, SlotAssociationStatus.SLOT_CONFIRMED, slot, kind, result_pose,
                confidence_value, count, "SLOT_CONFIRMED_NOT_STABLE"
            )
        if confidence_value < self.min_confidence:
            return SlotAssociationResult(
                True, SlotAssociationStatus.SLOT_CONFIRMED, slot, kind, result_pose,
                confidence_value, count, "LOW_CONFIDENCE"
            )
        return SlotAssociationResult(
            True, SlotAssociationStatus.GRASPABLE, slot, kind, result_pose,
            confidence_value, count, "STABLE_PER_KIND_EVIDENCE"
        )

    def associate_instance(
        self,
        instance: ObjectInstance,
        slot: ShelfSlot,
        *,
        timestamp: float | None = None,
        confidence: float | None = None,
        projection_valid: bool = True,
    ) -> SlotAssociationResult:
        if not isinstance(instance, ObjectInstance):
            raise TypeError("instance must be an ObjectInstance")
        if instance.slot_key is not None and instance.slot_key != slot.slot_key:
            return SlotAssociationResult(
                False, SlotAssociationStatus.REJECTED, slot, instance.kind, None,
                0.0, 0, "INSTANCE_ALREADY_ASSOCIATED_TO_DIFFERENT_SLOT"
            )
        result = self.observe(
            slot,
            instance.kind,
            instance.pose,
            timestamp=timestamp,
            confidence=confidence if confidence is not None else instance.confidence,
            projection_valid=projection_valid,
        )
        if result.success and result.pose is not None:
            instance.aruco_id = slot.aruco_id
            instance.slot_key = slot.slot_key
            instance.slot_association_confidence = result.confidence
            instance.slot_association_timestamp = result.pose.timestamp
            if result.status is SlotAssociationStatus.GRASPABLE:
                instance.status = ObjectStatus.GRASPABLE
            elif result.status is SlotAssociationStatus.SLOT_CONFIRMED:
                instance.status = ObjectStatus.SLOT_CONFIRMED
        return result

    def can_grasp(self, instance: ObjectInstance, *, now: float) -> bool:
        if not isinstance(instance, ObjectInstance):
            raise TypeError("instance must be an ObjectInstance")
        if instance.slot_key is None or instance.aruco_id is None:
            return False
        if instance.status not in (ObjectStatus.GRASPABLE, ObjectStatus.RESERVED):
            return False
        result = self.latest(instance.slot_key, instance.kind, now=now)
        return bool(result and result.graspable and result.pose is not None)

    def latest(self, slot_key: str, kind: str, *, now: float) -> SlotAssociationResult | None:
        belief = self._beliefs.get((slot_key, kind))
        if belief is None:
            return None
        self._prune(belief, now)
        robust = self._robust_estimate(belief, now)
        if robust is None:
            return SlotAssociationResult(
                False, SlotAssociationStatus.STALE, belief.slot, kind, None,
                0.0, 0, "NO_FRESH_EVIDENCE"
            )
        pose, confidence_value, count = robust
        status = (
            SlotAssociationStatus.GRASPABLE
            if count >= self.min_frames and confidence_value >= self.min_confidence
            else SlotAssociationStatus.SLOT_CONFIRMED
        )
        return SlotAssociationResult(
            True, status, belief.slot, kind, pose, confidence_value, count,
            "FRESH_EVIDENCE"
        )

    def belief(self, slot_key: str, kind: str) -> SlotKindBelief | None:
        return self._beliefs.get((slot_key, kind))

    def _validate_inputs(
        self,
        slot: ShelfSlot,
        kind: str,
        pose: ObjectPose,
        timestamp: float | None,
        confidence: float | None,
    ) -> None:
        if not isinstance(slot, ShelfSlot):
            raise TypeError("slot must be a ShelfSlot")
        if not isinstance(kind, str) or not kind.strip():
            raise ValueError("kind must be a non-empty string")
        if not isinstance(pose, ObjectPose):
            raise TypeError("pose must be an ObjectPose")
        if timestamp is not None and (not math.isfinite(timestamp) or timestamp < 0.0):
            raise ValueError("timestamp must be finite and non-negative")
        if confidence is not None and (not math.isfinite(confidence) or not 0.0 <= confidence <= 1.0):
            raise ValueError("confidence must be finite and in [0, 1]")

    def _prune(self, belief: SlotKindBelief, now: float) -> None:
        belief.samples[:] = [
            sample for sample in belief.samples
            if now - sample.pose.timestamp <= self.max_sample_age_sec
        ]

    def _robust_estimate(
        self, belief: SlotKindBelief, now: float
    ) -> tuple[ObjectPose, float, int] | None:
        samples = [
            sample for sample in belief.samples
            if now - sample.pose.timestamp <= self.max_sample_age_sec
            and sample.projection_valid
        ]
        if not samples:
            return None
        points = np.array([[s.pose.x, s.pose.y, s.pose.z] for s in samples], dtype=float)
        med = np.median(points, axis=0)
        abs_dev = np.abs(points - med)
        mad = np.median(abs_dev, axis=0)
        threshold = np.maximum(self.mad_scale * mad, 0.02)
        inlier_mask = np.all(abs_dev <= threshold, axis=1)
        inliers = [sample for sample, keep in zip(samples, inlier_mask) if keep]
        if not inliers:
            return None
        inlier_points = np.array([[s.pose.x, s.pose.y, s.pose.z] for s in inliers], dtype=float)
        robust_point = np.median(inlier_points, axis=0)
        variance = float(np.max(np.var(inlier_points, axis=0)))
        confidence_value = float(np.median([s.confidence for s in inliers]))
        newest = max(s.pose.timestamp for s in inliers)
        frame_id = inliers[-1].pose.frame_id
        pose = ObjectPose(
            float(robust_point[0]), float(robust_point[1]), float(robust_point[2]),
            frame_id, newest, confidence_value,
        )
        if variance > self.max_variance_m2:
            return pose, confidence_value, 0
        return pose, confidence_value, len(inliers)
