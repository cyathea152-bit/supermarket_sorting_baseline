"""Small odom-frame pose controller whose output must pass the base supervisor."""

from dataclasses import dataclass
import math

import numpy as np


def wrap_to_pi(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class OdomGoal:
    x_m: float
    y_m: float
    yaw_rad: float

    def __post_init__(self):
        if not np.all(np.isfinite((self.x_m, self.y_m, self.yaw_rad))):
            raise ValueError("odom goal must be finite")


@dataclass(frozen=True)
class VelocityIntent:
    linear_mps: float
    angular_rps: float
    reached: bool
    phase: str


def target_facing_standoff_from_pose(
    odom_target_xyz_m, current_xy_m, standoff_m: float
) -> OdomGoal:
    target = np.asarray(odom_target_xyz_m, dtype=float)
    current = np.asarray(current_xy_m, dtype=float)
    if (
        target.shape != (3,)
        or current.shape != (2,)
        or not np.all(np.isfinite(target))
        or not np.all(np.isfinite(current))
        or not np.isfinite(standoff_m)
        or standoff_m <= 0.0
    ):
        raise ValueError("target, current pose, and standoff must be finite")
    delta = target[:2] - current
    distance = float(np.linalg.norm(delta))
    if distance <= standoff_m:
        raise ValueError("current base is already inside the requested standoff")
    unit = delta / distance
    xy = target[:2] - unit * float(standoff_m)
    yaw = math.atan2(unit[1], unit[0])
    return OdomGoal(float(xy[0]), float(xy[1]), yaw)


class OdomPoseController:
    """Turn, drive forward, then settle at a final odom yaw."""

    def __init__(
        self,
        *,
        position_tolerance_m=0.045,
        yaw_tolerance_rad=0.025,
        max_linear_mps=0.20,
        max_angular_rps=0.45,
    ):
        values = np.asarray(
            (
                position_tolerance_m,
                yaw_tolerance_rad,
                max_linear_mps,
                max_angular_rps,
            ),
            dtype=float,
        )
        if not np.all(np.isfinite(values)) or np.any(values <= 0.0):
            raise ValueError("controller limits must be finite and positive")
        self.position_tolerance_m = float(position_tolerance_m)
        self.yaw_tolerance_rad = float(yaw_tolerance_rad)
        self.max_linear_mps = float(max_linear_mps)
        self.max_angular_rps = float(max_angular_rps)
        self.goal = None
        self.phase = "IDLE"

    def set_goal(self, goal: OdomGoal):
        if not isinstance(goal, OdomGoal):
            raise TypeError("goal must be OdomGoal")
        self.goal = goal
        self.phase = "TURN_TO_POINT"

    def stop(self) -> VelocityIntent:
        self.phase = "IDLE"
        return VelocityIntent(0.0, 0.0, False, self.phase)

    def update(self, x_m: float, y_m: float, yaw_rad: float) -> VelocityIntent:
        if self.goal is None:
            return VelocityIntent(0.0, 0.0, False, "IDLE")
        pose = np.asarray((x_m, y_m, yaw_rad), dtype=float)
        if not np.all(np.isfinite(pose)):
            self.phase = "INVALID_ODOM"
            return VelocityIntent(0.0, 0.0, False, self.phase)

        dx = self.goal.x_m - x_m
        dy = self.goal.y_m - y_m
        distance = math.hypot(dx, dy)
        if distance > self.position_tolerance_m:
            bearing_error = wrap_to_pi(math.atan2(dy, dx) - yaw_rad)
            if self.phase == "TURN_TO_POINT" and abs(bearing_error) > 0.035:
                angular = float(
                    np.clip(1.8 * bearing_error, -self.max_angular_rps, self.max_angular_rps)
                )
                return VelocityIntent(0.0, angular, False, self.phase)
            self.phase = "DRIVE"
            if abs(bearing_error) > math.pi / 2.0:
                self.phase = "TURN_TO_POINT"
                return VelocityIntent(0.0, 0.0, False, self.phase)
            linear = min(self.max_linear_mps, 0.7 * distance)
            linear *= max(0.0, math.cos(bearing_error))
            angular = 0.0
            if abs(bearing_error) > 0.035 and distance > 0.20:
                angular = float(
                    np.clip(1.5 * bearing_error, -self.max_angular_rps, self.max_angular_rps)
                )
            return VelocityIntent(float(linear), angular, False, self.phase)

        self.phase = "FINAL_YAW"
        yaw_error = wrap_to_pi(self.goal.yaw_rad - yaw_rad)
        if abs(yaw_error) <= self.yaw_tolerance_rad:
            self.phase = "REACHED"
            return VelocityIntent(0.0, 0.0, True, self.phase)
        angular = float(
            np.clip(1.5 * yaw_error, -self.max_angular_rps, self.max_angular_rps)
        )
        return VelocityIntent(0.0, angular, False, self.phase)
