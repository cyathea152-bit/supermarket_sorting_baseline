"""Pure R1.5 approach, settling, and odom reassociation helpers."""

from dataclasses import dataclass
from enum import Enum
from typing import Iterable, Optional

import numpy as np

from common.target_snapshot import transform_point, validate_transform


class ReassociationStatus(str, Enum):
    UNIQUE = "UNIQUE"
    NONE = "TARGET_REACQUISITION_FAILED"
    AMBIGUOUS = "TARGET_REACQUISITION_AMBIGUOUS"


@dataclass(frozen=True)
class ApproachPose:
    name: str
    xy_m: tuple[float, float]
    yaw_rad: float


@dataclass(frozen=True)
class ReassociatedCandidate:
    source_index: int
    odom_xyz_m: tuple[float, float, float]
    residual_m: float


@dataclass(frozen=True)
class ReassociationResult:
    status: ReassociationStatus
    compatible: tuple[ReassociatedCandidate, ...]

    @property
    def selected_index(self) -> Optional[int]:
        if self.status != ReassociationStatus.UNIQUE:
            return None
        return self.compatible[0].source_index


def select_observation_pose(
    odom_xyz_m, poses: Iterable[ApproachPose]
) -> ApproachPose:
    """Select the existing odom-frame pose nearest the overview target."""

    target = np.asarray(odom_xyz_m, dtype=float)
    candidates = tuple(poses)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise ValueError("P_odom_object must contain three finite values")
    if not candidates:
        raise ValueError("at least one observation pose is required")
    for pose in candidates:
        values = np.asarray((*pose.xy_m, pose.yaw_rad), dtype=float)
        if values.shape != (3,) or not np.all(np.isfinite(values)):
            raise ValueError("observation pose must be finite")
    return min(
        candidates,
        key=lambda pose: float(np.linalg.norm(target[:2] - np.asarray(pose.xy_m))),
    )


def reassociate_candidates(
    *,
    overview_odom_xyz_m,
    t_odom_base_new,
    candidate_base_xyz_m: Iterable[tuple[float, float, float]],
    max_distance_m: float,
) -> ReassociationResult:
    """Associate only a unique same-kind candidate in the stable odom frame."""

    overview = np.asarray(overview_odom_xyz_m, dtype=float)
    if overview.shape != (3,) or not np.all(np.isfinite(overview)):
        raise ValueError("overview odom point must be finite")
    transform = validate_transform(t_odom_base_new, "T_odom_base_new")
    if not np.isfinite(max_distance_m) or max_distance_m <= 0.0:
        raise ValueError("max_distance_m must be positive")

    compatible = []
    for index, base_point in enumerate(candidate_base_xyz_m):
        try:
            odom_point = transform_point(transform, base_point, "T_odom_base_new")
        except ValueError:
            continue
        residual = float(np.linalg.norm(np.asarray(odom_point) - overview))
        if residual <= max_distance_m:
            compatible.append(ReassociatedCandidate(index, odom_point, residual))

    if not compatible:
        status = ReassociationStatus.NONE
    elif len(compatible) > 1:
        status = ReassociationStatus.AMBIGUOUS
    else:
        status = ReassociationStatus.UNIQUE
    return ReassociationResult(status, tuple(compatible))


class BaseSettleTracker:
    """Require continuously still odometry with bounded positional drift."""

    def __init__(
        self,
        settle_sec: float = 0.75,
        max_linear_speed_mps: float = 0.01,
        max_angular_speed_rps: float = 0.02,
        max_drift_m: float = 0.01,
    ):
        values = np.asarray(
            (settle_sec, max_linear_speed_mps, max_angular_speed_rps, max_drift_m),
            dtype=float,
        )
        if not np.all(np.isfinite(values)) or np.any(values <= 0.0):
            raise ValueError("settle thresholds must be positive")
        self.settle_sec = float(settle_sec)
        self.max_linear_speed_mps = float(max_linear_speed_mps)
        self.max_angular_speed_rps = float(max_angular_speed_rps)
        self.max_drift_m = float(max_drift_m)
        self.started_at = None
        self.start_xy = None

    def reset(self):
        self.started_at = None
        self.start_xy = None

    def update(self, *, now: float, xy_m, linear_speed_mps: float, angular_speed_rps: float) -> bool:
        values = np.asarray((now, *xy_m, linear_speed_mps, angular_speed_rps), dtype=float)
        if values.shape != (5,) or not np.all(np.isfinite(values)):
            self.reset()
            return False
        still = (
            abs(linear_speed_mps) <= self.max_linear_speed_mps
            and abs(angular_speed_rps) <= self.max_angular_speed_rps
        )
        if not still:
            self.reset()
            return False
        xy = values[1:3]
        if self.started_at is None:
            self.started_at = float(now)
            self.start_xy = xy.copy()
            return False
        if float(np.linalg.norm(xy - self.start_xy)) > self.max_drift_m:
            self.started_at = float(now)
            self.start_xy = xy.copy()
            return False
        return float(now) - self.started_at >= self.settle_sec


def aisle_aligned_observation_xy(
    odom_target_xyz_m,
    *,
    observation_distance_m: float = 2.00,
    aisle_x_m: float = 1.80,
) -> tuple[float, float]:
    """Place a target-facing view on V3's public open aisle lane.

    Seed32 RGB verified an unobstructed full shelf at 1.40 m, but the sandwich
    model still had no task-class detection.  The default therefore backs away
    to 2.00 m to recover the trained overview scale; it never creeps closer on
    detection failure.  Target-relative Y and final yaw are recomputed from the
    random odom snapshot.  The 1.80 m lane is laser-validated in this scene.
    """

    target = np.asarray(odom_target_xyz_m, dtype=float)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise ValueError("odom target must contain three finite values")
    values = np.asarray((observation_distance_m, aisle_x_m), dtype=float)
    if not np.all(np.isfinite(values)) or observation_distance_m <= 0.0:
        raise ValueError("observation distance and aisle X must be finite")
    lateral = float(target[0] - aisle_x_m)
    if abs(lateral) >= observation_distance_m:
        raise ValueError("target is too far laterally from the public aisle")
    longitudinal = float(np.sqrt(observation_distance_m**2 - lateral**2))
    return float(aisle_x_m), float(target[1] - longitudinal)


def observation_route(
    current_xy_m,
    goal_xy_m,
    *,
    aisle_x_m: float = 1.92,
    direct_lateral_tolerance_m: float = 1.00,
) -> tuple[tuple[float, float], ...]:
    """Avoid an aisle detour when already level with the observation point."""

    current = np.asarray(current_xy_m, dtype=float)
    goal = np.asarray(goal_xy_m, dtype=float)
    values = np.asarray((aisle_x_m, direct_lateral_tolerance_m), dtype=float)
    if (
        current.shape != (2,)
        or goal.shape != (2,)
        or not np.all(np.isfinite(current))
        or not np.all(np.isfinite(goal))
        or not np.all(np.isfinite(values))
        or direct_lateral_tolerance_m <= 0.0
    ):
        raise ValueError("observation route inputs must be finite")
    goal_tuple = tuple(map(float, goal))
    if abs(current[1] - goal[1]) <= direct_lateral_tolerance_m:
        return (goal_tuple,)
    return ((float(aisle_x_m), float(goal[1])), goal_tuple)


class LaserSafetyGate:
    """Fail-closed inline velocity gate backed by public LaserScan data.

    This keeps V3's small controller architecture, but adopts the validated
    v2.1 distances and its important rejection of isolated one-ray outliers.
    Obstacles must form a contiguous scan cluster before causing an emergency
    or side/rear block; a robust sector percentile still drives slowdown.
    """

    def __init__(
        self,
        *,
        hard_stop_m: float = 0.55,
        slow_distance_m: float = 1.20,
        side_stop_m: float = 0.50,
        rear_stop_m: float = 0.50,
        max_scan_age_s: float = 1.10,
        front_sector_deg: float = 60.0,
        side_sector_deg: float = 50.0,
        rear_sector_deg: float = 60.0,
        minimum_valid_points: int = 8,
        minimum_cluster_points: int = 3,
    ):
        values = np.asarray(
            (
                hard_stop_m,
                slow_distance_m,
                side_stop_m,
                rear_stop_m,
                max_scan_age_s,
                front_sector_deg,
                side_sector_deg,
                rear_sector_deg,
            ),
            dtype=float,
        )
        if not np.all(np.isfinite(values)) or np.any(values <= 0.0):
            raise ValueError("laser gate thresholds must be positive")
        if slow_distance_m <= hard_stop_m:
            raise ValueError("slow distance must exceed hard-stop distance")
        if any(angle > 180.0 for angle in values[5:]):
            raise ValueError("laser sector angles cannot exceed 180 degrees")
        if type(minimum_valid_points) is not int or minimum_valid_points < 1:
            raise ValueError("minimum_valid_points must be a positive integer")
        if type(minimum_cluster_points) is not int or minimum_cluster_points < 1:
            raise ValueError("minimum_cluster_points must be a positive integer")
        self.hard_stop_m = float(hard_stop_m)
        self.slow_distance_m = float(slow_distance_m)
        self.side_stop_m = float(side_stop_m)
        self.rear_stop_m = float(rear_stop_m)
        self.max_scan_age_s = float(max_scan_age_s)
        self.front_half_rad = np.deg2rad(front_sector_deg / 2.0)
        self.side_half_rad = np.deg2rad(side_sector_deg / 2.0)
        self.rear_half_rad = np.deg2rad(rear_sector_deg / 2.0)
        self.minimum_valid_points = minimum_valid_points
        self.minimum_cluster_points = minimum_cluster_points
        self.received_at = None
        self.scan_valid = False
        self.front_min_m = None
        self.rear_min_m = None
        self.all_min_m = None
        self.left_min_m = None
        self.right_min_m = None
        self.front_emergency = False
        self.rear_blocked = False
        self.left_blocked = False
        self.right_blocked = False

    @staticmethod
    def _robust_distance(indexed_values):
        if not indexed_values:
            return None
        ordered = np.sort([value for _, value in indexed_values])
        index = max(0, int(np.ceil(ordered.size * 0.10)) - 1)
        return float(ordered[index])

    def _cluster_distance(self, indexed_values, threshold):
        best = None
        run = []
        previous_index = None
        for index, value in indexed_values:
            if value <= threshold:
                if previous_index is None or index != previous_index + 1:
                    run = []
                run.append(value)
            else:
                run = []
            if len(run) >= self.minimum_cluster_points:
                candidate = min(run)
                best = candidate if best is None else min(best, candidate)
            previous_index = index
        return None if best is None else float(best)

    def _sector_distance(self, indexed_values, threshold):
        cluster = self._cluster_distance(indexed_values, threshold)
        robust = self._robust_distance(indexed_values)
        return cluster if cluster is not None else robust, cluster

    def update(
        self,
        *,
        ranges,
        angle_min: float,
        angle_increment: float,
        received_at: float,
        range_min: float = 0.0,
        range_max: float = np.inf,
    ):
        ranges = np.asarray(ranges, dtype=float)
        metadata = np.asarray(
            (angle_min, angle_increment, received_at, range_min), dtype=float
        )
        self.received_at = float(received_at) if np.isfinite(received_at) else None
        self.scan_valid = False
        if (
            ranges.ndim != 1
            or not ranges.size
            or not np.all(np.isfinite(metadata))
            or angle_increment <= 0.0
            or range_min < 0.0
            or np.isnan(range_max)
            or range_max <= range_min
        ):
            return
        angles = angle_min + np.arange(ranges.size, dtype=float) * angle_increment
        angles = np.arctan2(np.sin(angles), np.cos(angles))
        valid = (
            np.isfinite(ranges)
            & (ranges > 0.0)
            & (ranges >= range_min)
            & (ranges <= range_max)
        )
        valid_indices = np.flatnonzero(valid)
        if valid_indices.size < self.minimum_valid_points:
            return

        def sector(mask):
            indices = np.flatnonzero(valid & mask)
            return [(int(index), float(ranges[index])) for index in indices]

        front = sector(np.abs(angles) <= self.front_half_rad)
        rear = sector(np.abs(np.abs(angles) - np.pi) <= self.rear_half_rad)
        left = sector(np.abs(angles - np.pi / 2.0) <= self.side_half_rad)
        right = sector(np.abs(angles + np.pi / 2.0) <= self.side_half_rad)
        self.front_min_m, front_cluster = self._sector_distance(
            front, self.slow_distance_m
        )
        self.rear_min_m, rear_cluster = self._sector_distance(rear, self.rear_stop_m)
        self.left_min_m, left_cluster = self._sector_distance(left, self.side_stop_m)
        self.right_min_m, right_cluster = self._sector_distance(right, self.side_stop_m)
        robust_distances = tuple(
            value
            for value in (
                self.front_min_m,
                self.rear_min_m,
                self.left_min_m,
                self.right_min_m,
            )
            if value is not None
        )
        self.all_min_m = min(robust_distances) if robust_distances else None
        self.front_emergency = (
            front_cluster is not None and front_cluster <= self.hard_stop_m
        )
        self.rear_blocked = (
            rear_cluster is not None and rear_cluster <= self.rear_stop_m
        )
        self.left_blocked = (
            left_cluster is not None and left_cluster <= self.side_stop_m
        )
        self.right_blocked = (
            right_cluster is not None and right_cluster <= self.side_stop_m
        )
        self.scan_valid = self.front_min_m is not None and self.rear_min_m is not None

    def filter(self, *, now: float, linear: float, angular: float) -> tuple[float, float, str]:
        if self.received_at is None or not np.isfinite(now):
            return 0.0, 0.0, "LASER_SCAN_STALE"
        scan_age = now - self.received_at
        if scan_age < 0.0 or scan_age > self.max_scan_age_s:
            return 0.0, 0.0, "LASER_SCAN_STALE"
        if not self.scan_valid:
            return 0.0, 0.0, "LASER_SCAN_INVALID"
        if linear > 0.0 and self.front_emergency:
            return 0.0, 0.0, "LASER_HARD_STOP"
        if linear < 0.0 and self.rear_blocked:
            return 0.0, 0.0, "LASER_REAR_STOP"
        turn_blocked = None
        if angular > 0.0 and self.left_blocked:
            angular = 0.0
            turn_blocked = "LASER_LEFT_STOP"
        elif angular < 0.0 and self.right_blocked:
            angular = 0.0
            turn_blocked = "LASER_RIGHT_STOP"
        scale = 1.0
        if linear > 0.0 and self.front_min_m < self.slow_distance_m:
            scale = (self.front_min_m - self.hard_stop_m) / (
                self.slow_distance_m - self.hard_stop_m
            )
            scale = float(np.clip(scale, 0.0, 1.0))
        status = "PASS"
        if scale < 1.0:
            status = "LASER_SLOW"
        if turn_blocked is not None:
            status = turn_blocked
        return float(linear * scale), float(angular), status
