"""Persistent semantic object instance model."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

from core.perception import ObjectPose


class ObjectStatus(str, Enum):
    UNKNOWN = "UNKNOWN"
    VISIBLE = "VISIBLE"
    SLOT_CONFIRMED = "SLOT_CONFIRMED"
    GRASPABLE = "GRASPABLE"
    RESERVED = "RESERVED"
    LOST = "LOST"
    PICKED = "PICKED"
    FAILED_FOR_PICK = "FAILED_FOR_PICK"


@dataclass
class ObjectInstance:
    instance_id: str
    class_name: str
    pose: ObjectPose
    confidence: float
    last_seen: float
    status: ObjectStatus = ObjectStatus.VISIBLE
    aruco_id: int | None = None
    slot_key: str | None = None
    slot_association_confidence: float = 0.0
    slot_association_timestamp: float = 0.0
    reservation_id: str | None = None
    grasp_attempts: int = 0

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
        if self.aruco_id is not None and (type(self.aruco_id) is not int or not 0 <= self.aruco_id <= 44):
            raise ValueError("aruco_id must be an integer in [0, 44] or None")
        if self.slot_key is not None and (not isinstance(self.slot_key, str) or not self.slot_key.strip()):
            raise ValueError("slot_key must be a non-empty string or None")
        if not math.isfinite(self.slot_association_confidence) or not 0.0 <= self.slot_association_confidence <= 1.0:
            raise ValueError("slot association confidence must be in [0, 1]")
        if not math.isfinite(self.slot_association_timestamp) or self.slot_association_timestamp < 0.0:
            raise ValueError("slot association timestamp must be finite and non-negative")
        if type(self.grasp_attempts) is not int or self.grasp_attempts < 0:
            raise ValueError("grasp_attempts must be a non-negative integer")

    @property
    def kind(self) -> str:
        """M4 domain alias; class_name remains the M3 wire-compatible field."""

        return self.class_name
