"""Task aggregate containing ordered targets and workflow state."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from core.task.target import Target


class TaskStatus(str, Enum):
    WAITING = "WAITING"
    SEARCHING = "SEARCHING"
    FOUND = "FOUND"
    PICKING = "PICKING"
    DELIVERING = "DELIVERING"
    DONE = "DONE"
    FAILED = "FAILED"


@dataclass
class Task:
    task_id: str
    targets: list[Target] = field(default_factory=list)
    status: TaskStatus = TaskStatus.WAITING
    current_target_index: int | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.task_id, str) or not self.task_id.strip():
            raise ValueError("task_id must be a non-empty string")
        if len({target.id for target in self.targets}) != len(self.targets):
            raise ValueError("task target ids must be unique")
        if not isinstance(self.status, TaskStatus):
            self.status = TaskStatus(self.status)
        if self.current_target_index is not None and not (
            0 <= self.current_target_index < len(self.targets)
        ):
            raise ValueError("current_target_index is out of range")

    @property
    def current_target(self) -> Target | None:
        if self.current_target_index is None:
            return None
        return self.targets[self.current_target_index]
