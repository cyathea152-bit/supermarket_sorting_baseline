"""A requested product target without any assumed physical location."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from core.task_message import SUPPORTED_KINDS


class TargetStatus(str, Enum):
    WAITING = "WAITING"
    SEARCHING = "SEARCHING"
    FOUND = "FOUND"
    PICKING = "PICKING"
    DELIVERING = "DELIVERING"
    DONE = "DONE"
    FAILED = "FAILED"


@dataclass
class Target:
    id: str
    kind: str
    quantity: int = 1
    status: TargetStatus = TargetStatus.WAITING

    def __post_init__(self) -> None:
        if not isinstance(self.id, str) or not self.id.strip():
            raise ValueError("target id must be a non-empty string")
        if self.kind not in SUPPORTED_KINDS:
            raise ValueError(f"unsupported target kind: {self.kind}")
        if type(self.quantity) is not int or self.quantity < 1:
            raise ValueError("target quantity must be a positive integer")
        if not isinstance(self.status, TargetStatus):
            self.status = TargetStatus(self.status)
