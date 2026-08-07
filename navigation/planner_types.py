"""Algorithm-independent path planning data types."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class PlannerFailureReason(str, Enum):
    START_OCCUPIED = "START_OCCUPIED"
    GOAL_OCCUPIED = "GOAL_OCCUPIED"
    NO_PATH = "NO_PATH"
    PLANNER_TIMEOUT = "PLANNER_TIMEOUT"
    INVALID_START = "INVALID_START"
    INVALID_GOAL = "INVALID_GOAL"


@dataclass(frozen=True)
class PathPoint:
    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class PlanRequest:
    start: tuple[float, float]
    goal: tuple[float, float]
    planning_timeout_sec: float | None = None


@dataclass(frozen=True)
class PlanResult:
    success: bool
    path: tuple[PathPoint, ...]
    reason: str
    planning_time: float
    expanded_nodes: int
    map_version: int

    @classmethod
    def failure(
        cls,
        reason: str | PlannerFailureReason,
        planning_time: float,
        expanded_nodes: int,
        map_version: int,
    ) -> "PlanResult":
        value = reason.value if isinstance(reason, PlannerFailureReason) else str(reason)
        return cls(False, (), value, planning_time, expanded_nodes, map_version)

