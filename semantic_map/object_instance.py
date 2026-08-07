"""Persistent semantic object instance model."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

from core.perception import ObjectPose


class ObjectStatus(str, Enum):
    UNKNOWN = "UNKNOWN"
    VISIBLE = "VISIBLE"
    LOST = "LOST"
    PICKED = "PICKED"


@dataclass
class ObjectInstance:
    instance_id: str
    class_name: str
    pose: ObjectPose
    confidence: float
    last_seen: float
    status: ObjectStatus = ObjectStatus.VISIBLE

    def __post_init__(self) -> None:
        if not isinstance(self.instance_id, str) or not self.instance_id.strip():
            raise ValueError("instance_id must be a non-empty string")
        if not isinstance(self.class_name, str) or not self.class_name.strip():
            raise ValueError("class_name must be a non-empty string")
        if not isinstance(self.pose, ObjectPose):
            raise TypeError("instance pose must be an ObjectPose")
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("instance confidence must be finite and in [0, 1]")
        if not math.isfinite(self.last_seen) or self.last_seen < 0.0:
            raise ValueError("last_seen must be finite and non-negative")
        if not isinstance(self.status, ObjectStatus):
            self.status = ObjectStatus(self.status)
