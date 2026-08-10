"""Public-pose projection used to decide whether a product can belong to a marker slot."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

from core.perception import MarkerObservation, ObjectPose


@dataclass(frozen=True)
class SlotProjectionResult:
    valid: bool
    marker: MarkerObservation | None
    distance_m: float
    timestamp_skew_sec: float
    reason: str


class PublicSlotProjector:
    def __init__(self, *, maximum_distance_m: float = 0.38, maximum_timestamp_skew_sec: float = 0.12, ambiguity_margin_m: float = 0.06) -> None:
        values = (maximum_distance_m, maximum_timestamp_skew_sec, ambiguity_margin_m)
        if any(not math.isfinite(value) or value <= 0.0 for value in values):
            raise ValueError("slot projection thresholds must be finite and positive")
        self.maximum_distance_m = maximum_distance_m
        self.maximum_timestamp_skew_sec = maximum_timestamp_skew_sec
        self.ambiguity_margin_m = ambiguity_margin_m

    def project(self, object_pose: ObjectPose, markers: Iterable[MarkerObservation]) -> SlotProjectionResult:
        if not isinstance(object_pose, ObjectPose):
            raise TypeError("object_pose must be ObjectPose")
        candidates = []
        for marker in markers:
            if not isinstance(marker, MarkerObservation):
                raise TypeError("markers must contain MarkerObservation")
            if marker.pose.frame_id != object_pose.frame_id:
                continue
            skew = abs(marker.timestamp - object_pose.timestamp)
            if skew > self.maximum_timestamp_skew_sec:
                continue
            distance = math.dist(
                (object_pose.x, object_pose.y, object_pose.z),
                (marker.pose.x, marker.pose.y, marker.pose.z),
            )
            candidates.append((distance, skew, marker))
        if not candidates:
            return SlotProjectionResult(False, None, math.inf, math.inf, "NO_TIME_ALIGNED_PUBLIC_MARKER")
        candidates.sort(key=lambda item: item[0])
        distance, skew, marker = candidates[0]
        if distance > self.maximum_distance_m:
            return SlotProjectionResult(False, marker, distance, skew, "OBJECT_OUTSIDE_SLOT_NEIGHBORHOOD")
        if len(candidates) > 1 and candidates[1][0] - distance < self.ambiguity_margin_m:
            return SlotProjectionResult(False, marker, distance, skew, "AMBIGUOUS_NEAREST_MARKER")
        return SlotProjectionResult(True, marker, distance, skew, "PUBLIC_POSE_NEAREST_SLOT")
