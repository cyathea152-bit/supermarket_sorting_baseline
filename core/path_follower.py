"""Explainable local path follower that only produces desired base commands."""

from __future__ import annotations

import math
from dataclasses import dataclass

from core.safety_limits import VelocityCommand
from navigation.costmap import Pose2D, RollingLocalCostmap
from navigation.planner_types import PathPoint


@dataclass(frozen=True)
class PathFollowerConfig:
    linear_speed: float = 0.22
    max_angular_speed: float = 1.0
    heading_kp: float = 2.0
    lookahead_distance: float = 0.35
    goal_tolerance: float = 0.15
    path_deviation_threshold: float = 0.50
    no_progress_timeout_sec: float = 8.0
    minimum_progress_distance: float = 0.05
    obstacle_stop_replan_count: int = 2
    replan_cooldown_sec: float = 1.0

    def __post_init__(self):
        values = (
            self.linear_speed,
            self.max_angular_speed,
            self.heading_kp,
            self.lookahead_distance,
            self.goal_tolerance,
            self.path_deviation_threshold,
            self.no_progress_timeout_sec,
            self.minimum_progress_distance,
            self.replan_cooldown_sec,
        )
        if any(not math.isfinite(value) or value <= 0 for value in values):
            raise ValueError("path follower parameters must be finite and positive")
        if type(self.obstacle_stop_replan_count) is not int or self.obstacle_stop_replan_count < 1:
            raise ValueError("obstacle_stop_replan_count must be a positive integer")


@dataclass(frozen=True)
class FollowerOutput:
    command: VelocityCommand
    reached_goal: bool
    replan_requested: bool
    reason: str
    distance_error: float | None
    heading_error: float | None
    target_index: int | None


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class PathFollower:
    def __init__(self, config: PathFollowerConfig | None = None):
        self.config = config or PathFollowerConfig()
        self._path: tuple[PathPoint, ...] = ()
        self._goal: PathPoint | None = None
        self._last_goal_distance: float | None = None
        self._last_progress_time: float | None = None
        self._obstacle_stop_count = 0
        self._last_replan_time = -math.inf
        self._cancelled = False

    @property
    def path(self) -> tuple[PathPoint, ...]:
        return self._path

    def set_path(self, path: tuple[PathPoint, ...] | list[PathPoint], now: float) -> None:
        if not path:
            raise ValueError("a successful follower path cannot be empty")
        self._path = tuple(path)
        self._goal = self._path[-1]
        self._last_goal_distance = None
        self._last_progress_time = float(now)
        self._obstacle_stop_count = 0
        self._cancelled = False

    def cancel(self) -> None:
        self._cancelled = True
        self._path = ()

    def tick(
        self,
        pose: Pose2D,
        now: float,
        *,
        costmap: RollingLocalCostmap | None = None,
        sensors_ready: bool = True,
    ) -> FollowerOutput:
        if self._cancelled:
            return self._stop("CANCELLED")
        if not sensors_ready:
            return self._stop("SENSOR_STALE")
        if not self._path or self._goal is None:
            return self._stop("NO_PATH", replan=True)

        goal_distance = math.hypot(self._goal.x - pose.x, self._goal.y - pose.y)
        if goal_distance <= self.config.goal_tolerance:
            return FollowerOutput(
                VelocityCommand(), True, False, "GOAL_REACHED", goal_distance, None, len(self._path) - 1
            )
        if self._last_goal_distance is None or goal_distance < self._last_goal_distance - self.config.minimum_progress_distance:
            self._last_goal_distance = goal_distance
            self._last_progress_time = float(now)
        elif self._last_progress_time is not None and now - self._last_progress_time > self.config.no_progress_timeout_sec:
            return self._stop("NO_PROGRESS", replan=True, distance=goal_distance)

        nearest_index = min(
            range(len(self._path)),
            key=lambda index: math.hypot(self._path[index].x - pose.x, self._path[index].y - pose.y),
        )
        nearest_distance = math.hypot(
            self._path[nearest_index].x - pose.x,
            self._path[nearest_index].y - pose.y,
        )
        if nearest_distance > self.config.path_deviation_threshold:
            return self._stop("PATH_DEVIATION", replan=True, distance=goal_distance)
        if costmap is not None and costmap.path_intersects(self._path[nearest_index + 1 :]):
            self._obstacle_stop_count += 1
            return self._stop(
                "PATH_BLOCKED",
                replan=self._obstacle_stop_count >= self.config.obstacle_stop_replan_count,
                distance=goal_distance,
            )
        self._obstacle_stop_count = 0

        target_index = nearest_index
        while target_index < len(self._path) - 1:
            distance = math.hypot(
                self._path[target_index].x - pose.x,
                self._path[target_index].y - pose.y,
            )
            if distance >= self.config.lookahead_distance:
                break
            target_index += 1
        target = self._path[target_index]
        heading = math.atan2(target.y - pose.y, target.x - pose.x)
        heading_error = _wrap(heading - pose.yaw)
        linear = self.config.linear_speed
        if abs(heading_error) > math.pi / 2:
            linear = 0.0
        else:
            linear *= max(0.0, math.cos(heading_error))
        angular = max(
            -self.config.max_angular_speed,
            min(self.config.max_angular_speed, self.config.heading_kp * heading_error),
        )
        return FollowerOutput(
            VelocityCommand(linear, angular),
            False,
            False,
            "TRACKING",
            goal_distance,
            heading_error,
            target_index,
        )

    def mark_replanned(self, now: float) -> None:
        self._last_replan_time = float(now)

    def can_replan(self, now: float) -> bool:
        return float(now) - self._last_replan_time >= self.config.replan_cooldown_sec

    def _stop(
        self,
        reason: str,
        *,
        replan: bool = False,
        distance: float | None = None,
    ) -> FollowerOutput:
        return FollowerOutput(
            VelocityCommand(),
            False,
            replan,
            reason,
            distance,
            None,
            None,
        )


def final_yaw_rate(current_yaw: float, goal_yaw: float, *, tolerance: float, kp: float, maximum: float) -> tuple[float, bool]:
    """Return a bounded in-place turn command after the XY path is complete."""

    values = (current_yaw, goal_yaw, tolerance, kp, maximum)
    if any(not math.isfinite(value) for value in values):
        raise ValueError("final yaw parameters must be finite")
    if tolerance <= 0.0 or kp <= 0.0 or maximum <= 0.0:
        raise ValueError("final yaw thresholds must be positive")
    error = (goal_yaw - current_yaw + math.pi) % (2.0 * math.pi) - math.pi
    if abs(error) <= tolerance:
        return 0.0, True
    return max(-maximum, min(maximum, kp * error)), False
