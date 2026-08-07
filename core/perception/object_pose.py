"""Depth-based object pose estimation with explicit failure results."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np


@dataclass(frozen=True)
class ObjectPose:
    x: float
    y: float
    z: float
    frame_id: str
    timestamp: float
    confidence: float

    def __post_init__(self) -> None:
        if any(not math.isfinite(value) for value in (self.x, self.y, self.z)):
            raise ValueError("object pose coordinates must be finite")
        if not isinstance(self.frame_id, str) or not self.frame_id.strip():
            raise ValueError("frame_id must be a non-empty string")
        if not math.isfinite(self.timestamp) or self.timestamp < 0.0:
            raise ValueError("timestamp must be finite and non-negative")
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be finite and in [0, 1]")


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    frame_id: str

    def __post_init__(self) -> None:
        if any(not math.isfinite(value) for value in (self.fx, self.fy, self.cx, self.cy)):
            raise ValueError("camera intrinsics must be finite")
        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError("camera focal lengths must be positive")
        if not isinstance(self.frame_id, str) or not self.frame_id.strip():
            raise ValueError("camera frame_id must be a non-empty string")


@dataclass(frozen=True)
class PoseEstimateResult:
    success: bool
    pose: ObjectPose | None
    reason: str
    valid_depth_samples: int = 0

    def __post_init__(self) -> None:
        if self.success != (self.pose is not None):
            raise ValueError("successful pose result must contain exactly one pose")
        if not isinstance(self.reason, str) or not self.reason:
            raise ValueError("pose result reason cannot be empty")
        if type(self.valid_depth_samples) is not int or self.valid_depth_samples < 0:
            raise ValueError("valid_depth_samples must be a non-negative integer")

    @classmethod
    def failure(cls, reason: str) -> "PoseEstimateResult":
        return cls(False, None, reason, 0)


class ObjectPoseEstimator:
    """Estimate an optical-frame point from a bbox and aligned depth image."""

    def __init__(
        self,
        *,
        depth_scale: float = 0.001,
        minimum_depth_m: float = 0.05,
        maximum_depth_m: float = 10.0,
    ) -> None:
        values = (depth_scale, minimum_depth_m, maximum_depth_m)
        if any(not math.isfinite(value) or value <= 0.0 for value in values):
            raise ValueError("depth scale and limits must be finite and positive")
        if minimum_depth_m >= maximum_depth_m:
            raise ValueError("minimum depth must be below maximum depth")
        self.depth_scale = depth_scale
        self.minimum_depth_m = minimum_depth_m
        self.maximum_depth_m = maximum_depth_m

    def estimate(
        self,
        bbox: Any,
        depth_image: Any,
        intrinsics: CameraIntrinsics,
        *,
        timestamp: float,
        detection_confidence: float = 1.0,
    ) -> PoseEstimateResult:
        from core.perception.detection import BoundingBox

        if not isinstance(bbox, BoundingBox):
            return PoseEstimateResult.failure("INVALID_BBOX")
        if not isinstance(intrinsics, CameraIntrinsics):
            return PoseEstimateResult.failure("INVALID_CAMERA_INFO")
        if not math.isfinite(timestamp) or timestamp < 0.0:
            return PoseEstimateResult.failure("INVALID_TIMESTAMP")
        if not math.isfinite(detection_confidence) or not 0.0 <= detection_confidence <= 1.0:
            return PoseEstimateResult.failure("INVALID_CONFIDENCE")
        try:
            depth = np.asarray(depth_image, dtype=np.float64)
        except (TypeError, ValueError):
            return PoseEstimateResult.failure("INVALID_DEPTH_IMAGE")
        if depth.ndim != 2 or depth.size == 0:
            return PoseEstimateResult.failure("INVALID_DEPTH_IMAGE")

        height, width = depth.shape
        x0 = max(0, min(width, int(math.floor(bbox.x_min))))
        x1 = max(0, min(width, int(math.ceil(bbox.x_max))))
        y0 = max(0, min(height, int(math.floor(bbox.y_min))))
        y1 = max(0, min(height, int(math.ceil(bbox.y_max))))
        if x1 <= x0 or y1 <= y0:
            return PoseEstimateResult.failure("BBOX_OUTSIDE_IMAGE")

        patch_m = depth[y0:y1, x0:x1] * self.depth_scale
        valid_mask = (
            np.isfinite(patch_m)
            & (patch_m >= self.minimum_depth_m)
            & (patch_m <= self.maximum_depth_m)
        )
        valid = patch_m[valid_mask]
        if valid.size == 0:
            return PoseEstimateResult.failure("INVALID_DEPTH")
        depth_m = float(np.median(valid))
        if not math.isfinite(depth_m) or depth_m <= 0.0:
            return PoseEstimateResult.failure("INVALID_DEPTH")

        u, v = bbox.center
        x = (u - intrinsics.cx) * depth_m / intrinsics.fx
        y = (v - intrinsics.cy) * depth_m / intrinsics.fy
        valid_fraction = float(valid.size) / float(patch_m.size)
        confidence = min(1.0, detection_confidence * valid_fraction)
        pose = ObjectPose(
            x=x,
            y=y,
            z=depth_m,
            frame_id=intrinsics.frame_id,
            timestamp=timestamp,
            confidence=confidence,
        )
        return PoseEstimateResult(True, pose, "OK", int(valid.size))
