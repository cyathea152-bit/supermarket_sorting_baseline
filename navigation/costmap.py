"""Rolling 2-D obstacle grid populated only from LaserScan and odometry."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any, Iterable


@dataclass(frozen=True)
class CostmapConfig:
    resolution: float = 0.10
    width: float = 6.0
    height: float = 6.0
    robot_radius: float = 0.22
    inflation_radius: float = 0.18
    obstacle_ttl_sec: float = 2.0
    occupied_threshold: int = 1

    def __post_init__(self):
        if not all(
            math.isfinite(value) and value > 0
            for value in (self.resolution, self.width, self.height, self.obstacle_ttl_sec)
        ) or not all(
            math.isfinite(value) and value >= 0
            for value in (self.robot_radius, self.inflation_radius)
        ):
            raise ValueError("costmap dimensions and TTL must be finite and positive")
        if type(self.occupied_threshold) is not int or self.occupied_threshold < 1:
            raise ValueError("occupied_threshold must be a positive integer")


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0


def _valid_scan_points(scan: Any) -> Iterable[tuple[float, float]]:
    ranges = getattr(scan, "ranges", None)
    angle_min = getattr(scan, "angle_min", math.nan)
    angle_increment = getattr(scan, "angle_increment", math.nan)
    range_min = getattr(scan, "range_min", math.nan)
    range_max = getattr(scan, "range_max", math.nan)
    if not isinstance(ranges, Sequence) or not ranges:
        return ()
    if not all(
        math.isfinite(float(value))
        for value in (angle_min, angle_increment, range_min, range_max)
    ) or angle_increment <= 0 or range_max <= range_min:
        return ()
    points: list[tuple[float, float]] = []
    for index, raw in enumerate(ranges):
        distance = float(raw)
        if (
            not math.isfinite(distance)
            or distance <= 0
            or distance < range_min
            or distance > range_max
        ):
            continue
        angle = angle_min + index * angle_increment
        points.append((distance * math.cos(angle), distance * math.sin(angle)))
    return points


class RollingLocalCostmap:
    """A local rolling grid with obstacle and temporary-block layers."""

    def __init__(self, config: CostmapConfig | None = None):
        self.config = config or CostmapConfig()
        self.cells_x = max(1, int(round(self.config.width / self.config.resolution)))
        self.cells_y = max(1, int(round(self.config.height / self.config.resolution)))
        self.pose = Pose2D(0.0, 0.0, 0.0)
        self.origin_x = -self.config.width / 2.0
        self.origin_y = -self.config.height / 2.0
        self.map_version = 0
        self._obstacles: dict[tuple[float, float], float] = {}
        self._temporary_blocks: set[tuple[int, int]] = set()
        self._occupied: set[tuple[int, int]] = set()

    @property
    def occupied_cells(self) -> frozenset[tuple[int, int]]:
        return frozenset(self._occupied)

    @property
    def obstacle_layer(self) -> tuple[tuple[float, float], ...]:
        return tuple(self._obstacles.keys())

    @property
    def inflation_layer(self) -> frozenset[tuple[int, int]]:
        return frozenset(self._occupied)

    @property
    def temporary_block_layer(self) -> frozenset[tuple[int, int]]:
        return frozenset(self._temporary_blocks)

    def world_to_grid(self, x: float, y: float) -> tuple[int, int] | None:
        gx = math.floor((float(x) - self.origin_x) / self.config.resolution)
        gy = math.floor((float(y) - self.origin_y) / self.config.resolution)
        if not (0 <= gx < self.cells_x and 0 <= gy < self.cells_y):
            return None
        return gx, gy

    def grid_to_world(self, gx: int, gy: int) -> tuple[float, float]:
        return (
            self.origin_x + (gx + 0.5) * self.config.resolution,
            self.origin_y + (gy + 0.5) * self.config.resolution,
        )

    def update_scan(self, scan: Any, pose: Pose2D, now: float) -> bool:
        self.pose = pose
        self.origin_x = pose.x - self.config.width / 2.0
        self.origin_y = pose.y - self.config.height / 2.0
        self.clear_expired(now)
        points = tuple(_valid_scan_points(scan))
        for local_x, local_y in points:
            world_x = pose.x + math.cos(pose.yaw) * local_x - math.sin(pose.yaw) * local_y
            world_y = pose.y + math.sin(pose.yaw) * local_x + math.cos(pose.yaw) * local_y
            if self.world_to_grid(world_x, world_y) is not None:
                self._obstacles[(world_x, world_y)] = float(now)
        self._rebuild()
        self.map_version += 1
        return bool(points)

    def insert_obstacle_world(self, x: float, y: float, now: float) -> bool:
        if self.world_to_grid(x, y) is None:
            return False
        self._obstacles[(float(x), float(y))] = float(now)
        self._rebuild()
        self.map_version += 1
        return True

    def add_temporary_block(self, gx: int, gy: int) -> None:
        if 0 <= gx < self.cells_x and 0 <= gy < self.cells_y:
            self._temporary_blocks.add((gx, gy))
            self._rebuild()
            self.map_version += 1

    def clear_temporary_blocks(self) -> None:
        if self._temporary_blocks:
            self._temporary_blocks.clear()
            self._rebuild()
            self.map_version += 1

    def clear_expired(self, now: float) -> None:
        cutoff = float(now) - self.config.obstacle_ttl_sec
        expired = [point for point, seen_at in self._obstacles.items() if seen_at < cutoff]
        for point in expired:
            del self._obstacles[point]
        if expired:
            self._rebuild()
            self.map_version += 1

    def is_occupied_cell(self, cell: tuple[int, int]) -> bool:
        return cell in self._occupied or cell in self._temporary_blocks

    def is_occupied_world(self, x: float, y: float) -> bool:
        cell = self.world_to_grid(x, y)
        return cell is None or self.is_occupied_cell(cell)

    def path_intersects(self, path: Iterable[Any]) -> bool:
        return any(self.is_occupied_world(point.x, point.y) for point in path)

    def _rebuild(self) -> None:
        occupied: set[tuple[int, int]] = set(self._temporary_blocks)
        inflation_cells = math.ceil(
            (self.config.robot_radius + self.config.inflation_radius)
            / self.config.resolution
        )
        for world_x, world_y in self._obstacles:
            cell = self.world_to_grid(world_x, world_y)
            if cell is None:
                continue
            cx, cy = cell
            for dx in range(-inflation_cells, inflation_cells + 1):
                for dy in range(-inflation_cells, inflation_cells + 1):
                    if dx * dx + dy * dy <= inflation_cells * inflation_cells:
                        candidate = (cx + dx, cy + dy)
                        if 0 <= candidate[0] < self.cells_x and 0 <= candidate[1] < self.cells_y:
                            occupied.add(candidate)
        self._occupied = occupied
