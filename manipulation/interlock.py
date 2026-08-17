"""Non-ROS manipulation motion lock used by the safety supervisor adapter."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class MotionInterlock:
    locked: bool = False
    reason: str = ""

    def engage(self, reason: str = "MANIPULATION") -> None:
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError("interlock reason must be non-empty")
        self.locked = True
        self.reason = reason

    def release(self) -> None:
        self.locked = False
        self.reason = ""

    def filter_desired(self, linear_x: float, angular_z: float) -> tuple[float, float]:
        if self.locked:
            return 0.0, 0.0
        return float(linear_x), float(angular_z)
