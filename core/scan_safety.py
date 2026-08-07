"""Robust LaserScan sector analysis for the final velocity safety layer."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class ScanSafetyConfig:
    front_sector_angle_deg: float = 60.0
    side_sector_angle_deg: float = 50.0
    rear_sector_angle_deg: float = 60.0
    emergency_stop_distance: float = 0.55
    slowdown_start_distance: float = 1.20
    side_stop_distance: float = 0.50
    rear_stop_distance: float = 0.50
    minimum_valid_points: int = 8
    minimum_obstacle_cluster_points: int = 3

    def __post_init__(self):
        angles = (
            self.front_sector_angle_deg,
            self.side_sector_angle_deg,
            self.rear_sector_angle_deg,
        )
        if any(not math.isfinite(value) or not 0 < value <= 180 for value in angles):
            raise ValueError("sector angles must be finite and in (0, 180]")
        distances = (
            self.emergency_stop_distance,
            self.slowdown_start_distance,
            self.side_stop_distance,
            self.rear_stop_distance,
        )
        if any(not math.isfinite(value) or value <= 0 for value in distances):
            raise ValueError("scan distances must be finite and positive")
        if self.emergency_stop_distance >= self.slowdown_start_distance:
            raise ValueError("emergency distance must be below slowdown distance")
        if type(self.minimum_valid_points) is not int or self.minimum_valid_points < 1:
            raise ValueError("minimum_valid_points must be positive")
        if (
            type(self.minimum_obstacle_cluster_points) is not int
            or self.minimum_obstacle_cluster_points < 1
        ):
            raise ValueError("minimum_obstacle_cluster_points must be positive")


@dataclass(frozen=True)
class ScanSectorResult:
    name: str
    valid_points: int
    robust_distance: float | None
    max_obstacle_cluster: int
    cluster_distance: float | None
    blocked: bool


@dataclass(frozen=True)
class ScanSafetyDecision:
    valid: bool
    reason: str
    valid_points: int
    front_center: ScanSectorResult
    front_left: ScanSectorResult
    front_right: ScanSectorResult
    left_side: ScanSectorResult
    right_side: ScanSectorResult
    rear: ScanSectorResult
    front_emergency: bool
    rear_emergency: bool
    left_side_blocked: bool
    right_side_blocked: bool
    linear_scale: float

    @property
    def emergency(self) -> bool:
        return self.front_emergency or self.rear_emergency

    def sector_distances(self) -> dict[str, float | None]:
        """Low-cost structured distances for safety traces.

        Cluster distance is preferred when present; otherwise the robust
        sector distance is reported. Invalid/missing scan data remains None.
        """
        return {
            f"{sector.name}_distance": (
                sector.cluster_distance
                if sector.cluster_distance is not None
                else sector.robust_distance
            )
            for sector in (
                self.front_center,
                self.front_left,
                self.front_right,
                self.left_side,
                self.right_side,
                self.rear,
            )
        }


def _angle_in_sector(angle: float, low: float, high: float) -> bool:
    return low <= angle <= high


def _robust_distance(values: list[float]) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = max(0, math.ceil(len(ordered) * 0.10) - 1)
    return ordered[index]


def _cluster_distance(
    indexed_values: list[tuple[int, float]],
    threshold: float,
    minimum_cluster_points: int,
) -> tuple[int, float | None]:
    if not indexed_values:
        return 0, None
    max_run = run = 0
    run_values: list[float] = []
    best_distance: float | None = None
    previous_index: int | None = None
    for index, value in indexed_values:
        if value <= threshold and previous_index is not None and index == previous_index + 1:
            run += 1
            run_values.append(value)
        elif value <= threshold:
            run = 1
            run_values = [value]
        else:
            if run >= minimum_cluster_points:
                candidate = min(run_values)
                best_distance = candidate if best_distance is None else min(best_distance, candidate)
            run = 0
            run_values = []
        max_run = max(max_run, run)
        previous_index = index
    if run >= minimum_cluster_points:
        candidate = min(run_values)
        best_distance = candidate if best_distance is None else min(best_distance, candidate)
    return max_run, best_distance


def _sector(
    name: str,
    indexed_values: list[tuple[int, float]],
    config: ScanSafetyConfig,
    threshold: float,
) -> ScanSectorResult:
    values = [value for _, value in indexed_values]
    cluster, cluster_distance = _cluster_distance(
        indexed_values, threshold, config.minimum_obstacle_cluster_points
    )
    return ScanSectorResult(
        name=name,
        valid_points=len(values),
        robust_distance=_robust_distance(values),
        max_obstacle_cluster=cluster,
        cluster_distance=cluster_distance,
        blocked=cluster >= config.minimum_obstacle_cluster_points,
    )


def _invalid(config: ScanSafetyConfig, reason: str) -> ScanSafetyDecision:
    empty = tuple(
        ScanSectorResult(name, 0, None, 0, None, False)
        for name in (
            "front_center",
            "front_left",
            "front_right",
            "left_side",
            "right_side",
            "rear",
        )
    )
    return ScanSafetyDecision(
        valid=False,
        reason=reason,
        valid_points=0,
        front_center=empty[0],
        front_left=empty[1],
        front_right=empty[2],
        left_side=empty[3],
        right_side=empty[4],
        rear=empty[5],
        front_emergency=False,
        rear_emergency=False,
        left_side_blocked=False,
        right_side_blocked=False,
        linear_scale=0.0,
    )


def evaluate_scan(scan: Any, config: ScanSafetyConfig | None = None) -> ScanSafetyDecision:
    """Analyze a ROS-like LaserScan object without importing ROS at test time."""

    config = config or ScanSafetyConfig()
    ranges = getattr(scan, "ranges", None)
    angle_min = getattr(scan, "angle_min", math.nan)
    angle_increment = getattr(scan, "angle_increment", math.nan)
    range_min = getattr(scan, "range_min", math.nan)
    range_max = getattr(scan, "range_max", math.nan)
    if (
        not isinstance(ranges, Sequence)
        or not ranges
        or not all(math.isfinite(float(value)) for value in (angle_min, angle_increment, range_min, range_max))
        or angle_increment <= 0
        or range_min < 0
        or range_max <= range_min
    ):
        return _invalid(config, "invalid_scan_metadata")

    valid: list[tuple[int, float, float]] = []
    for index, raw in enumerate(ranges):
        value = float(raw)
        if not math.isfinite(value) or value <= 0 or value < range_min or value > range_max:
            continue
        angle = math.atan2(
            math.sin(angle_min + index * angle_increment),
            math.cos(angle_min + index * angle_increment),
        )
        valid.append((index, value, angle))
    if len(valid) < config.minimum_valid_points:
        return _invalid(config, "insufficient_valid_points")

    half_front = math.radians(config.front_sector_angle_deg / 2.0)
    half_side = math.radians(config.side_sector_angle_deg / 2.0)
    half_rear = math.radians(config.rear_sector_angle_deg / 2.0)
    sectors: dict[str, list[tuple[int, float]]] = {name: [] for name in (
        "front_center", "front_left", "front_right", "left_side", "right_side", "rear"
    )}
    for index, value, angle in valid:
        if _angle_in_sector(angle, -half_front, half_front):
            sectors["front_center"].append((index, value))
        elif _angle_in_sector(angle, half_front, math.pi / 2 - half_side):
            sectors["front_left"].append((index, value))
        elif _angle_in_sector(angle, -math.pi / 2 + half_side, -half_front):
            sectors["front_right"].append((index, value))
        elif _angle_in_sector(angle, math.pi / 2 - half_side, math.pi / 2 + half_side):
            sectors["left_side"].append((index, value))
        elif _angle_in_sector(angle, -math.pi / 2 - half_side, -math.pi / 2 + half_side):
            sectors["right_side"].append((index, value))
        elif abs(abs(angle) - math.pi) <= half_rear:
            sectors["rear"].append((index, value))

    results = {
        name: _sector(name, values, config, config.slowdown_start_distance)
        for name, values in sectors.items()
    }
    front = results["front_center"]
    rear = results["rear"]
    front_emergency = (
        front.max_obstacle_cluster >= config.minimum_obstacle_cluster_points
        and front.cluster_distance is not None
        and front.cluster_distance <= config.emergency_stop_distance
    )
    rear_emergency = (
        rear.max_obstacle_cluster >= config.minimum_obstacle_cluster_points
        and rear.cluster_distance is not None
        and rear.cluster_distance <= config.rear_stop_distance
    )
    left_blocked = (
        results["left_side"].blocked
        and results["left_side"].cluster_distance is not None
        and results["left_side"].cluster_distance <= config.side_stop_distance
    )
    right_blocked = (
        results["right_side"].blocked
        and results["right_side"].cluster_distance is not None
        and results["right_side"].cluster_distance <= config.side_stop_distance
    )
    scale = 1.0
    front_distance = front.cluster_distance or front.robust_distance
    if front_distance is not None and front_distance < config.slowdown_start_distance:
        scale = max(
            0.0,
            min(
                1.0,
                (front_distance - config.emergency_stop_distance)
                / (config.slowdown_start_distance - config.emergency_stop_distance),
            ),
        )
    reason = ""
    if front_emergency:
        reason = "FRONT_OBSTACLE_EMERGENCY"
    elif rear_emergency:
        reason = "REAR_OBSTACLE"
    elif left_blocked or right_blocked:
        reason = "SIDE_OBSTACLE"
    return ScanSafetyDecision(
        valid=True,
        reason=reason,
        valid_points=len(valid),
        front_center=front,
        front_left=results["front_left"],
        front_right=results["front_right"],
        left_side=results["left_side"],
        right_side=results["right_side"],
        rear=rear,
        front_emergency=front_emergency,
        rear_emergency=rear_emergency,
        left_side_blocked=left_blocked,
        right_side_blocked=right_blocked,
        linear_scale=scale,
    )
