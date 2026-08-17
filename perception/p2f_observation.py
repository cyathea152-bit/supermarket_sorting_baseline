"""Public-sensor observation windows and noise statistics for M4.6-P2f."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Iterable, Sequence

import numpy as np

from manipulation.slot_relative_displacement import (
    ObservationQuality,
    SlotRelativeObservation,
)


def _vector(value: Iterable[float], size: int, name: str) -> tuple[float, ...]:
    result = tuple(float(item) for item in value)
    if len(result) != size or any(not math.isfinite(item) for item in result):
        raise ValueError(f"{name} must contain {size} finite values")
    return result


@dataclass(frozen=True)
class PublicObservationSample:
    """One joined public RGB-D/ArUco/robot sample.

    Sensor timestamps stay separate intentionally.  Equal values are allowed
    when publishers genuinely share a clock tick; callers must not synthesize
    missing timestamps by copying the RGB timestamp.
    """

    rgb_timestamp: float
    depth_timestamp: float
    joint_timestamp: float
    odom_timestamp: float
    marker_timestamp: float
    marker_id: int
    object_camera_pose: tuple[float, float, float]
    object_world_pose: tuple[float, float, float]
    marker_camera_pose: tuple[float, float, float]
    marker_world_pose: tuple[float, float, float]
    bbox: tuple[float, float, float, float]
    confidence: float
    valid_depth_count: int
    valid_depth_ratio: float
    depth_median_m: float
    depth_mad_m: float
    depth_percentiles_m: tuple[float, float, float]
    odom_pose: tuple[float, float, float]
    spine: float
    head_joints: tuple[float, float]
    arm_joints: tuple[float, ...]
    quality: ObservationQuality

    def __post_init__(self) -> None:
        timestamps = (
            self.rgb_timestamp, self.depth_timestamp, self.joint_timestamp,
            self.odom_timestamp, self.marker_timestamp,
        )
        if any(not math.isfinite(float(value)) or value < 0.0 for value in timestamps):
            raise ValueError("public observation timestamps must be finite and non-negative")
        if type(self.marker_id) is not int or self.marker_id not in range(45):
            raise ValueError("marker id must be in [0, 44]")
        _vector(self.object_camera_pose, 3, "object camera pose")
        _vector(self.object_world_pose, 3, "object world pose")
        _vector(self.marker_camera_pose, 3, "marker camera pose")
        _vector(self.marker_world_pose, 3, "marker world pose")
        _vector(self.bbox, 4, "bbox")
        _vector(self.depth_percentiles_m, 3, "depth percentiles")
        _vector(self.odom_pose, 3, "odom pose")
        _vector(self.head_joints, 2, "head joints")
        if not self.arm_joints:
            raise ValueError("arm joints cannot be empty")
        _vector(self.arm_joints, len(self.arm_joints), "arm joints")
        if not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be in [0, 1]")
        if type(self.valid_depth_count) is not int or self.valid_depth_count < 0:
            raise ValueError("valid depth count must be non-negative")
        if not 0.0 <= self.valid_depth_ratio <= 1.0:
            raise ValueError("valid depth ratio must be in [0, 1]")
        if self.depth_mad_m < 0.0 or not math.isfinite(self.depth_mad_m):
            raise ValueError("depth MAD must be finite and non-negative")
        if not math.isfinite(self.depth_median_m):
            raise ValueError("depth median must be finite")
        if not math.isfinite(self.spine):
            raise ValueError("spine must be finite")
        if not isinstance(self.quality, ObservationQuality):
            raise TypeError("quality must be ObservationQuality")

    @property
    def maximum_time_skew_sec(self) -> float:
        values = (
            self.rgb_timestamp, self.depth_timestamp, self.joint_timestamp,
            self.odom_timestamp, self.marker_timestamp,
        )
        return float(max(values) - min(values))

    @property
    def slot_relative_pose(self) -> tuple[float, float, float]:
        return tuple(
            float(object_value - marker_value)
            for object_value, marker_value in zip(
                self.object_world_pose, self.marker_world_pose
            )
        )

    def as_dict(self) -> dict:
        payload = asdict(self)
        payload["slot_relative_pose"] = list(self.slot_relative_pose)
        payload["maximum_time_skew_sec"] = self.maximum_time_skew_sec
        payload["quality"] = asdict(self.quality)
        return payload

    def as_slot_observation(self) -> SlotRelativeObservation:
        return SlotRelativeObservation(
            timestamp=self.rgb_timestamp,
            object_world_pose=self.object_world_pose,
            marker_world_pose=self.marker_world_pose,
            quality=self.quality,
            object_camera_pose=self.object_camera_pose,
            marker_camera_pose=self.marker_camera_pose,
            depth_timestamp=self.depth_timestamp,
            joint_timestamp=self.joint_timestamp,
            odom_timestamp=self.odom_timestamp,
            marker_timestamp=self.marker_timestamp,
        )


@dataclass(frozen=True)
class NoiseStatistics:
    count: int
    mean: tuple[float, ...]
    std: tuple[float, ...]
    mad: tuple[float, ...]
    minimum: tuple[float, ...]
    maximum: tuple[float, ...]
    range: tuple[float, ...]

    def as_dict(self) -> dict:
        return asdict(self)


def noise_statistics(values: Sequence[Iterable[float]]) -> NoiseStatistics:
    matrix = np.asarray([tuple(value) for value in values], dtype=float)
    if matrix.ndim != 2 or matrix.shape[0] == 0 or not np.all(np.isfinite(matrix)):
        raise ValueError("noise values must be a non-empty finite matrix")
    median = np.median(matrix, axis=0)
    mad = np.median(np.abs(matrix - median), axis=0)
    minimum = np.min(matrix, axis=0)
    maximum = np.max(matrix, axis=0)
    return NoiseStatistics(
        int(matrix.shape[0]),
        tuple(map(float, np.mean(matrix, axis=0))),
        tuple(map(float, np.std(matrix, axis=0))),
        tuple(map(float, mad)),
        tuple(map(float, minimum)),
        tuple(map(float, maximum)),
        tuple(map(float, maximum - minimum)),
    )


def window_noise_statistics(samples: Sequence[PublicObservationSample]) -> dict[str, NoiseStatistics]:
    if not samples:
        raise ValueError("at least one observation is required")
    return {
        "object_camera": noise_statistics([sample.object_camera_pose for sample in samples]),
        "object_world": noise_statistics([sample.object_world_pose for sample in samples]),
        "marker_camera": noise_statistics([sample.marker_camera_pose for sample in samples]),
        "marker_world": noise_statistics([sample.marker_world_pose for sample in samples]),
        "slot_relative": noise_statistics([sample.slot_relative_pose for sample in samples]),
        "depth": noise_statistics([[sample.depth_median_m] for sample in samples]),
    }


class ObservationWindow:
    """Collect samples while making quality and marker refresh explicit."""

    def __init__(self, *, minimum_samples: int = 10, maximum_time_skew_sec: float = 0.05) -> None:
        if type(minimum_samples) is not int or minimum_samples < 2:
            raise ValueError("minimum_samples must be an integer >= 2")
        if not math.isfinite(maximum_time_skew_sec) or maximum_time_skew_sec <= 0.0:
            raise ValueError("maximum_time_skew_sec must be finite and positive")
        self.minimum_samples = minimum_samples
        self.maximum_time_skew_sec = float(maximum_time_skew_sec)
        self.samples: list[PublicObservationSample] = []

    def add(self, sample: PublicObservationSample) -> bool:
        if not isinstance(sample, PublicObservationSample):
            raise TypeError("observation window accepts PublicObservationSample")
        self.samples.append(sample)
        return sample.quality.valid and sample.maximum_time_skew_sec <= self.maximum_time_skew_sec

    @property
    def qualified_samples(self) -> tuple[PublicObservationSample, ...]:
        return tuple(
            sample for sample in self.samples
            if sample.quality.valid and sample.maximum_time_skew_sec <= self.maximum_time_skew_sec
        )

    @property
    def ready(self) -> bool:
        return len(self.qualified_samples) >= self.minimum_samples

    @property
    def marker_refreshed_each_sample(self) -> bool:
        if len(self.samples) < 2:
            return False
        timestamps = [sample.marker_timestamp for sample in self.samples]
        return all(later > earlier for earlier, later in zip(timestamps, timestamps[1:]))

    @property
    def marker_refresh_count(self) -> int:
        return len({sample.marker_timestamp for sample in self.samples})

    def require_ready(self) -> tuple[PublicObservationSample, ...]:
        if not self.ready:
            raise ValueError("BASELINE_WINDOW_INSUFFICIENT_OR_LOW_QUALITY")
        return self.qualified_samples
