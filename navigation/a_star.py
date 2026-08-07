"""Bounded 8-connected A* over the rolling local costmap."""

from __future__ import annotations

import heapq
import math
import time

from navigation.costmap import RollingLocalCostmap
from navigation.planner_types import (
    PathPoint,
    PlanRequest,
    PlanResult,
    PlannerFailureReason,
)


class AStarPlanner:
    def __init__(self, default_timeout_sec: float = 0.20, max_expanded_nodes: int = 100000):
        if default_timeout_sec <= 0 or max_expanded_nodes < 1:
            raise ValueError("planner bounds must be positive")
        self.default_timeout_sec = float(default_timeout_sec)
        self.max_expanded_nodes = int(max_expanded_nodes)

    def plan(self, costmap: RollingLocalCostmap, request: PlanRequest) -> PlanResult:
        started = time.monotonic()
        timeout = (
            self.default_timeout_sec
            if request.planning_timeout_sec is None
            else float(request.planning_timeout_sec)
        )
        if not all(math.isfinite(value) for value in (*request.start, *request.goal)):
            reason = PlannerFailureReason.INVALID_START.value
            return PlanResult.failure(reason, 0.0, 0, costmap.map_version)
        start = costmap.world_to_grid(*request.start)
        goal = costmap.world_to_grid(*request.goal)
        if start is None:
            return PlanResult.failure(PlannerFailureReason.INVALID_START, 0.0, 0, costmap.map_version)
        if goal is None:
            return PlanResult.failure(PlannerFailureReason.INVALID_GOAL, 0.0, 0, costmap.map_version)
        if costmap.is_occupied_cell(start):
            return PlanResult.failure(PlannerFailureReason.START_OCCUPIED, 0.0, 0, costmap.map_version)
        if costmap.is_occupied_cell(goal):
            return PlanResult.failure(PlannerFailureReason.GOAL_OCCUPIED, 0.0, 0, costmap.map_version)
        if start == goal:
            point = costmap.grid_to_world(*start)
            return PlanResult(True, (PathPoint(*point),),  "ok", 0.0, 0, costmap.map_version)

        frontier: list[tuple[float, int, tuple[int, int]]] = []
        counter = 0
        heapq.heappush(frontier, (0.0, counter, start))
        came_from: dict[tuple[int, int], tuple[int, int] | None] = {start: None}
        cost_so_far: dict[tuple[int, int], float] = {start: 0.0}
        expanded = 0
        reached = False
        while frontier:
            if time.monotonic() - started > timeout or expanded >= self.max_expanded_nodes:
                elapsed = time.monotonic() - started
                return PlanResult.failure(
                    PlannerFailureReason.PLANNER_TIMEOUT,
                    elapsed,
                    expanded,
                    costmap.map_version,
                )
            _, _, current = heapq.heappop(frontier)
            expanded += 1
            if current == goal:
                reached = True
                break
            for neighbour, move_cost in self._neighbours(costmap, current):
                new_cost = cost_so_far[current] + move_cost
                if new_cost >= cost_so_far.get(neighbour, math.inf):
                    continue
                cost_so_far[neighbour] = new_cost
                counter += 1
                priority = new_cost + self._heuristic(neighbour, goal)
                heapq.heappush(frontier, (priority, counter, neighbour))
                came_from[neighbour] = current
        elapsed = time.monotonic() - started
        if not reached:
            return PlanResult.failure(
                PlannerFailureReason.NO_PATH,
                elapsed,
                expanded,
                costmap.map_version,
            )
        cells: list[tuple[int, int]] = []
        current: tuple[int, int] | None = goal
        while current is not None:
            cells.append(current)
            current = came_from[current]
        cells.reverse()
        path = tuple(PathPoint(*costmap.grid_to_world(*cell)) for cell in cells)
        if not path:
            return PlanResult.failure(
                PlannerFailureReason.NO_PATH,
                elapsed,
                expanded,
                costmap.map_version,
            )
        return PlanResult(True, path, "ok", elapsed, expanded, costmap.map_version)

    @staticmethod
    def _heuristic(a: tuple[int, int], b: tuple[int, int]) -> float:
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)

    @staticmethod
    def _neighbours(costmap: RollingLocalCostmap, cell: tuple[int, int]):
        cx, cy = cell
        for dx, dy, move_cost in (
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, math.sqrt(2.0)), (-1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0)),
        ):
            candidate = (cx + dx, cy + dy)
            if costmap.is_occupied_cell(candidate):
                continue
            if dx and dy and (
                costmap.is_occupied_cell((cx + dx, cy))
                or costmap.is_occupied_cell((cx, cy + dy))
            ):
                continue
            if not (0 <= candidate[0] < costmap.cells_x and 0 <= candidate[1] < costmap.cells_y):
                continue
            yield candidate, move_cost

