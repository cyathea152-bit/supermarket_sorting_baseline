"""ArUco observation contract without product binding assumptions."""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Any

from core.perception.object_pose import ObjectPose


@dataclass(frozen=True)
class MarkerObservation:
    marker_id: int
    pose: ObjectPose
    timestamp: float

    def __post_init__(self) -> None:
        if type(self.marker_id) is not int or self.marker_id < 0:
            raise ValueError("marker_id must be a non-negative integer")
        if not isinstance(self.pose, ObjectPose):
            raise TypeError("marker pose must be an ObjectPose")
        if not math.isfinite(self.timestamp) or self.timestamp < 0.0:
            raise ValueError("marker timestamp must be finite and non-negative")


class ArucoDetector(ABC):
    """Image-to-marker interface; marker IDs are never mapped to products here."""

    @abstractmethod
    def detect(
        self, image: Any, *, timestamp: float, frame_id: str
    ) -> tuple[MarkerObservation, ...]:
        raise NotImplementedError
