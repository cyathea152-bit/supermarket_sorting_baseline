"""Robust, public-evidence displacement checks relative to a shelf marker.

The live grasp path historically used one world-frame RGB-D point.  This
module keeps the physical displacement threshold unchanged while requiring a
stable before/after window and an independent marker-relative measurement.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Iterable, Sequence

import numpy as np


def _xyz(value: Iterable[float], name: str) -> np.ndarray:
    result = np.asarray(tuple(value), dtype=float)
    if result.shape != (3,) or not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must contain three finite values")
    return result


@dataclass(frozen=True)
class ObservationQuality:
    """Quality metadata carried with one RGB-D/ArUco observation."""

    detection_confidence: float = 1.0
    valid_depth_ratio: float = 1.0
    depth_mad: float = 0.0
    bbox_truncation: float = 0.0
    occlusion_indicator: bool = False
    marker_stability: bool = True
    timestamp_alignment: float | bool = 0.0
    minimum_detection_confidence: float = 0.65
    minimum_valid_depth_ratio: float = 0.25
    maximum_depth_mad: float = 0.03
    maximum_bbox_truncation: float = 0.30
    maximum_timestamp_alignment: float = 0.05

    def __post_init__(self) -> None:
        numeric = (
            self.detection_confidence,
            self.valid_depth_ratio,
            self.depth_mad,
            self.bbox_truncation,
            self.minimum_detection_confidence,
            self.minimum_valid_depth_ratio,
            self.maximum_depth_mad,
            self.maximum_bbox_truncation,
            self.maximum_timestamp_alignment,
        )
        if any(not math.isfinite(float(value)) for value in numeric):
            raise ValueError("observation quality values must be finite")
        if not 0.0 <= self.detection_confidence <= 1.0:
            raise ValueError("detection confidence must be in [0, 1]")
        if not 0.0 <= self.valid_depth_ratio <= 1.0:
            raise ValueError("valid depth ratio must be in [0, 1]")
        if self.depth_mad < 0.0 or not 0.0 <= self.bbox_truncation <= 1.0:
            raise ValueError("depth MAD and bbox truncation must be non-negative")
        if self.minimum_detection_confidence <= 0.0 or not 0.0 < self.minimum_valid_depth_ratio <= 1.0:
            raise ValueError("quality minima are invalid")
        if self.maximum_depth_mad <= 0.0 or self.maximum_bbox_truncation < 0.0:
            raise ValueError("quality maxima are invalid")
        if (
            not isinstance(self.timestamp_alignment, bool)
            and (
                not math.isfinite(float(self.timestamp_alignment))
                or self.timestamp_alignment < 0.0
            )
        ) or self.maximum_timestamp_alignment <= 0.0:
            raise ValueError("timestamp alignment is invalid")

    @property
    def timestamp_alignment_error(self) -> float:
        if isinstance(self.timestamp_alignment, bool):
            return 0.0 if self.timestamp_alignment else math.inf
        return float(self.timestamp_alignment)

    @property
    def valid(self) -> bool:
        return (
            self.detection_confidence >= self.minimum_detection_confidence
            and self.valid_depth_ratio >= self.minimum_valid_depth_ratio
            and self.depth_mad <= self.maximum_depth_mad
            and self.bbox_truncation <= self.maximum_bbox_truncation
            and not self.occlusion_indicator
            and bool(self.marker_stability)
            and self.timestamp_alignment_error <= self.maximum_timestamp_alignment
        )

    @property
    def is_valid(self) -> bool:
        return self.valid

    @property
    def invalid_reasons(self) -> tuple[str, ...]:
        reasons = []
        if self.detection_confidence < self.minimum_detection_confidence:
            reasons.append("LOW_DETECTION_CONFIDENCE")
        if self.valid_depth_ratio < self.minimum_valid_depth_ratio:
            reasons.append("LOW_VALID_DEPTH_RATIO")
        if self.depth_mad > self.maximum_depth_mad:
            reasons.append("DEPTH_MAD_TOO_LARGE")
        if self.bbox_truncation > self.maximum_bbox_truncation:
            reasons.append("BBOX_TRUNCATED")
        if self.occlusion_indicator:
            reasons.append("OCCLUDED")
        if not self.marker_stability:
            reasons.append("MARKER_UNSTABLE")
        if self.timestamp_alignment_error > self.maximum_timestamp_alignment:
            reasons.append("TIMESTAMP_MISALIGNED")
        return tuple(reasons)


@dataclass(frozen=True)
class SlotRelativeObservation:
    """One timestamped object/marker observation in public coordinate frames."""

    timestamp: float
    object_world_pose: tuple[float, float, float]
    marker_world_pose: tuple[float, float, float]
    quality: ObservationQuality = ObservationQuality()
    object_camera_pose: tuple[float, float, float] | None = None
    marker_camera_pose: tuple[float, float, float] | None = None
    depth_timestamp: float | None = None
    joint_timestamp: float | None = None
    odom_timestamp: float | None = None
    marker_timestamp: float | None = None

    def __post_init__(self) -> None:
        timestamps = (self.timestamp, self.depth_timestamp, self.joint_timestamp,
                      self.odom_timestamp, self.marker_timestamp)
        if any(value is not None and (not math.isfinite(value) or value < 0.0) for value in timestamps):
            raise ValueError("observation timestamps must be finite and non-negative")
        if not math.isfinite(self.timestamp) or self.timestamp < 0.0:
            raise ValueError("observation timestamp must be finite and non-negative")
        _xyz(self.object_world_pose, "object world pose")
        _xyz(self.marker_world_pose, "marker world pose")
        if self.object_camera_pose is not None:
            _xyz(self.object_camera_pose, "object camera pose")
        if self.marker_camera_pose is not None:
            _xyz(self.marker_camera_pose, "marker camera pose")
        if not isinstance(self.quality, ObservationQuality):
            raise TypeError("quality must be ObservationQuality")

    @property
    def slot_relative_pose(self) -> tuple[float, float, float]:
        return tuple(map(float, _xyz(self.object_world_pose, "object world pose") - _xyz(self.marker_world_pose, "marker world pose")))

    @property
    def marker_object_pose(self) -> tuple[float, float, float]:
        return self.slot_relative_pose


class DisplacementClassification(str, Enum):
    CONFIRMED_DISPLACEMENT = "CONFIRMED_DISPLACEMENT"
    NO_DISPLACEMENT = "NO_DISPLACEMENT"
    OBSERVATION_UNCERTAIN = "OBSERVATION_UNCERTAIN"


@dataclass(frozen=True)
class SlotRelativeDisplacementResult:
    classification: DisplacementClassification
    world_displacement_m: float
    slot_relative_displacement_m: float
    marker_world_displacement_m: float
    camera_displacement_m: float | None
    baseline_sample_count: int
    post_sample_count: int
    reason: str
    baseline_slot_relative_pose: tuple[float, float, float] | None = None
    post_slot_relative_pose: tuple[float, float, float] | None = None

    @property
    def status(self) -> DisplacementClassification:
        return self.classification

    @property
    def confirmed(self) -> bool:
        return self.classification is DisplacementClassification.CONFIRMED_DISPLACEMENT

    @property
    def world_displacement(self) -> float:
        return self.world_displacement_m

    @property
    def slot_relative_displacement(self) -> float:
        return self.slot_relative_displacement_m


class SlotRelativeDisplacementEstimator:
    """Compare robust before/after windows without trusting a single frame."""

    def __init__(self, *, maximum_displacement_m: float = 0.025,
                 minimum_stable_samples: int = 3,
                 maximum_window_mad_m: float = 0.012) -> None:
        if not math.isfinite(maximum_displacement_m) or maximum_displacement_m <= 0.0:
            raise ValueError("maximum displacement must be finite and positive")
        if type(minimum_stable_samples) is not int or minimum_stable_samples < 2:
            raise ValueError("minimum stable samples must be an integer >= 2")
        if not math.isfinite(maximum_window_mad_m) or maximum_window_mad_m <= 0.0:
            raise ValueError("window MAD must be finite and positive")
        self.maximum_displacement_m = float(maximum_displacement_m)
        self.minimum_stable_samples = minimum_stable_samples
        self.maximum_window_mad_m = float(maximum_window_mad_m)

    @staticmethod
    def _median(samples: Sequence[SlotRelativeObservation], attr: str) -> np.ndarray:
        return np.median(np.asarray([_xyz(getattr(sample, attr), attr) for sample in samples]), axis=0)

    @staticmethod
    def slot_relative_pose(
        object_world_pose: Iterable[float], marker_world_pose: Iterable[float]
    ) -> tuple[float, float, float]:
        """Return ``T_marker_object`` translation for public XYZ poses."""
        return tuple(map(float, _xyz(object_world_pose, "object world pose") - _xyz(marker_world_pose, "marker world pose")))

    relative_pose = slot_relative_pose

    def _window(self, values: Iterable[SlotRelativeObservation]) -> tuple[list[SlotRelativeObservation], str | None]:
        samples = list(values)
        if len(samples) < self.minimum_stable_samples:
            return samples, "INSUFFICIENT_STABLE_SAMPLES"
        invalid = [sample for sample in samples if not sample.quality.valid]
        if invalid:
            reasons = sorted({reason for sample in invalid for reason in sample.quality.invalid_reasons})
            return samples, "OBSERVATION_QUALITY_INVALID" + (":" + ",".join(reasons) if reasons else "")
        for sample in samples:
            if sample.marker_timestamp is not None and abs(sample.timestamp - sample.marker_timestamp) > sample.quality.maximum_timestamp_alignment:
                return samples, "MARKER_TIMESTAMP_MISALIGNED"
        relative = np.asarray([sample.slot_relative_pose for sample in samples], dtype=float)
        mad = np.median(np.abs(relative - np.median(relative, axis=0)), axis=0)
        if float(np.max(mad)) > self.maximum_window_mad_m:
            return samples, "WINDOW_NOT_STABLE"
        return samples, None

    def evaluate(self, baseline: Iterable[SlotRelativeObservation], post: Iterable[SlotRelativeObservation]) -> SlotRelativeDisplacementResult:
        before, before_error = self._window(baseline)
        after, after_error = self._window(post)
        if before_error or after_error:
            reason = before_error or after_error or "OBSERVATION_WINDOW_INVALID"
            return SlotRelativeDisplacementResult(
                DisplacementClassification.OBSERVATION_UNCERTAIN, math.inf, math.inf, math.inf, None,
                len(before), len(after), reason,
            )
        baseline_world = self._median(before, "object_world_pose")
        post_world = self._median(after, "object_world_pose")
        baseline_marker = self._median(before, "marker_world_pose")
        post_marker = self._median(after, "marker_world_pose")
        baseline_relative = np.median(np.asarray([sample.slot_relative_pose for sample in before]), axis=0)
        post_relative = np.median(np.asarray([sample.slot_relative_pose for sample in after]), axis=0)
        world_delta = float(np.linalg.norm(post_world - baseline_world))
        marker_delta = float(np.linalg.norm(post_marker - baseline_marker))
        relative_delta = float(np.linalg.norm(post_relative - baseline_relative))

        camera_values = [sample.object_camera_pose for sample in before + after]
        camera_delta = None
        if all(value is not None for value in camera_values):
            camera_before = np.median(np.asarray([sample.object_camera_pose for sample in before]), axis=0)
            camera_after = np.median(np.asarray([sample.object_camera_pose for sample in after]), axis=0)
            camera_delta = float(np.linalg.norm(camera_after - camera_before))

        threshold = self.maximum_displacement_m
        world_large = world_delta > threshold
        relative_large = relative_delta > threshold
        marker_large = marker_delta > threshold
        camera_large = camera_delta is not None and camera_delta > threshold
        if world_large and not relative_large and marker_large:
            classification = DisplacementClassification.NO_DISPLACEMENT
            reason = "OBJECT_AND_MARKER_COMMON_WORLD_SHIFT"
        elif camera_large and not relative_large:
            classification = DisplacementClassification.OBSERVATION_UNCERTAIN
            reason = "CAMERA_FRAME_POSE_JUMP"
        elif relative_large and world_large:
            classification = DisplacementClassification.CONFIRMED_DISPLACEMENT
            reason = "SLOT_RELATIVE_AND_WORLD_DISPLACEMENT_CONFIRMED"
        elif not relative_large and not world_large:
            classification = DisplacementClassification.NO_DISPLACEMENT
            reason = "SLOT_RELATIVE_OBJECT_STABLE"
        else:
            classification = DisplacementClassification.OBSERVATION_UNCERTAIN
            reason = "WORLD_AND_SLOT_RELATIVE_EVIDENCE_CONFLICT"
        return SlotRelativeDisplacementResult(
            classification, world_delta, relative_delta, marker_delta, camera_delta,
            len(before), len(after), reason,
            tuple(map(float, baseline_relative)), tuple(map(float, post_relative)),
        )

    compare = evaluate
