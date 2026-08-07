"""Validated, ROS-independent visual detection format."""

from __future__ import annotations

import math
from dataclasses import dataclass

from core.perception.object_pose import ObjectPose


@dataclass(frozen=True)
class BoundingBox:
    x_min: float
    y_min: float
    x_max: float
    y_max: float

    def __post_init__(self) -> None:
        values = (self.x_min, self.y_min, self.x_max, self.y_max)
        if any(not math.isfinite(float(value)) for value in values):
            raise ValueError("bbox coordinates must be finite")
        if self.x_min < 0 or self.y_min < 0:
            raise ValueError("bbox coordinates cannot be negative")
        if self.x_max <= self.x_min or self.y_max <= self.y_min:
            raise ValueError("bbox must have positive width and height")

    @property
    def center(self) -> tuple[float, float]:
        return ((self.x_min + self.x_max) / 2.0, (self.y_min + self.y_max) / 2.0)


@dataclass(frozen=True)
class Detection:
    class_name: str
    confidence: float
    bbox: BoundingBox
    timestamp: float
    camera_frame: str
    position_3d: ObjectPose | None = None
    source: str = "unknown"

    def __post_init__(self) -> None:
        if not isinstance(self.class_name, str) or not self.class_name.strip():
            raise ValueError("class_name must be a non-empty string")
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be finite and in [0, 1]")
        if not isinstance(self.bbox, BoundingBox):
            raise TypeError("bbox must be a BoundingBox")
        if not math.isfinite(self.timestamp) or self.timestamp < 0.0:
            raise ValueError("timestamp must be finite and non-negative")
        if not isinstance(self.camera_frame, str) or not self.camera_frame.strip():
            raise ValueError("camera_frame must be a non-empty string")
        if self.position_3d is not None and not isinstance(self.position_3d, ObjectPose):
            raise TypeError("position_3d must be an ObjectPose or None")
        if not isinstance(self.source, str) or not self.source.strip():
            raise ValueError("source must be a non-empty string")
