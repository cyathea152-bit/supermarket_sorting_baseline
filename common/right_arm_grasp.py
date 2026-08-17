"""Right-arm Cartesian grasp planning from a fresh base-frame surface point."""

from dataclasses import dataclass
import math

import numpy as np

from kinematics.mmk2_kdl import MMK2Kdl


# Public MMK2 G2 tool-model calibration. It defines geometry only; no scene,
# shelf, route, task, or object pose from an earlier controller is reused.
MODEL_TOOL_ROTATION = np.asarray(
    (
        (0.93909533, -0.34348620, 0.01082593),
        (0.34365571, 0.93870412, -0.02711702),
        (-0.00084802, 0.02918586, 0.99957364),
    ),
    dtype=float,
)
EE_TO_GRASP_CENTER_M = np.asarray((0.0, 0.010, -0.023), dtype=float)


@dataclass(frozen=True)
class GraspGeometry:
    surface_to_center_forward_m: float = 0.0265
    pregrasp_offset_m: float = 0.20
    feed_offsets_m: tuple[float, ...] = (-0.12, -0.06, 0.0)
    lift_m: float = 0.08
    carry_retract_m: float = 0.12
    open_position: float = 1.0
    close_position: float = 0.08

    def __post_init__(self):
        scalars = np.asarray(
            (
                self.surface_to_center_forward_m,
                self.pregrasp_offset_m,
                *self.feed_offsets_m,
                self.lift_m,
                self.carry_retract_m,
                self.open_position,
                self.close_position,
            ),
            dtype=float,
        )
        if not np.all(np.isfinite(scalars)):
            raise ValueError("grasp geometry must be finite")
        if (
            self.surface_to_center_forward_m <= 0.0
            or self.pregrasp_offset_m <= 0.0
            or self.lift_m <= 0.0
            or self.carry_retract_m <= 0.0
            or not 0.0 <= self.close_position < self.open_position
        ):
            raise ValueError("grasp geometry distances or gripper positions are invalid")
        if not self.feed_offsets_m or self.feed_offsets_m[-1] != 0.0:
            raise ValueError("feed path must terminate at the grasp center")
        if any(
            later <= earlier
            for earlier, later in zip(self.feed_offsets_m, self.feed_offsets_m[1:])
        ):
            raise ValueError("feed offsets must increase monotonically")


@dataclass(frozen=True)
class ArmWaypoint:
    name: str
    ee_xyz_m: tuple[float, float, float]
    joints_rad: tuple[float, ...]
    position_error_m: float
    rotation_error_rad: float


@dataclass(frozen=True)
class RightArmGraspPlan:
    object_center_base_m: tuple[float, float, float]
    grasp_ee_base_m: tuple[float, float, float]
    preclose_waypoints: tuple[ArmWaypoint, ...]
    postclose_waypoints: tuple[ArmWaypoint, ...]
    slide_position_m: float

    @property
    def all_waypoints(self):
        return self.preclose_waypoints + self.postclose_waypoints


def _rotation_error(actual, desired):
    delta = np.asarray(actual).T @ np.asarray(desired)
    cosine = float(np.clip((np.trace(delta) - 1.0) * 0.5, -1.0, 1.0))
    return math.acos(cosine)


def _select_solution(solutions, reference, joint_limits):
    if solutions is None:
        raise ValueError("IK_RETURNED_NONE")
    array = np.asarray(solutions, dtype=float)
    if array.ndim == 1:
        array = array.reshape(1, -1)
    if array.ndim != 2 or array.shape[1] != 7 or not np.all(np.isfinite(array)):
        raise ValueError("IK_RESULT_INVALID")
    limits = np.asarray(joint_limits, dtype=float)
    valid = array[
        np.all(array >= limits[:, 0], axis=1)
        & np.all(array <= limits[:, 1], axis=1)
    ]
    if not valid.size:
        raise ValueError("IK_JOINT_LIMIT_REJECTION")
    distances = np.linalg.norm(valid[:, 1:] - reference, axis=1)
    return valid[int(np.argmin(distances))]


def plan_right_arm_grasp(
    surface_base_xyz_m,
    *,
    slide_position_m: float,
    current_arm_joints_rad,
    geometry: GraspGeometry = GraspGeometry(),
    kdl: MMK2Kdl | None = None,
) -> RightArmGraspPlan:
    """Solve and FK-check every waypoint before any publisher is needed."""

    surface = np.asarray(surface_base_xyz_m, dtype=float)
    current = np.asarray(current_arm_joints_rad, dtype=float)
    if (
        surface.shape != (3,)
        or current.shape != (6,)
        or not np.all(np.isfinite(np.r_[surface, current, slide_position_m]))
    ):
        raise ValueError("grasp input coordinates must be finite")
    solver = kdl or MMK2Kdl(iteration=1)
    if not solver.spine.joint_limits[0] <= slide_position_m <= solver.spine.joint_limits[1]:
        raise ValueError("slide position is outside public model limits")

    object_center = surface.copy()
    object_center[0] += geometry.surface_to_center_forward_m
    grasp_ee = object_center - MODEL_TOOL_ROTATION @ EE_TO_GRASP_CENTER_M
    targets = [("pregrasp", grasp_ee + np.asarray((-geometry.pregrasp_offset_m, 0.0, 0.0)))]
    targets.extend(
        (f"feed_{index + 1}", grasp_ee + np.asarray((offset, 0.0, 0.0)))
        for index, offset in enumerate(geometry.feed_offsets_m)
    )
    lifted = grasp_ee + np.asarray((0.0, 0.0, geometry.lift_m))
    carry = lifted + np.asarray((-geometry.carry_retract_m, 0.0, 0.0))
    targets.extend((("lift", lifted), ("carry_retract", carry)))

    limits = [tuple(solver.spine.joint_limits)] + [
        tuple(item) for item in solver.right_arm.dh.joints_limit
    ]
    reference = current.copy()
    waypoints = []
    for name, position in targets:
        transform = np.eye(4)
        transform[:3, :3] = MODEL_TOOL_ROTATION
        transform[:3, 3] = position
        solutions = solver.inverse_kinematics(
            T_left=None,
            T_right=transform,
            ref_pos=np.r_[slide_position_m, reference],
            target_height=slide_position_m,
        )
        selected = _select_solution(solutions, reference, limits)
        joints = selected[1:]
        _, actual = solver.forward_kinematics(
            np.r_[slide_position_m, joints], index="right"
        )
        position_error = float(np.linalg.norm(actual[:3, 3] - position))
        rotation_error = _rotation_error(actual[:3, :3], MODEL_TOOL_ROTATION)
        if position_error > 0.008 or rotation_error > 0.08:
            raise ValueError(
                f"FK_VALIDATION_FAILED:{name}:{position_error:.6f}:{rotation_error:.6f}"
            )
        if float(np.max(np.abs(joints - reference))) > 2.60:
            raise ValueError(f"UNSAFE_JOINT_BRANCH_CHANGE:{name}")
        waypoints.append(
            ArmWaypoint(
                name,
                tuple(map(float, position)),
                tuple(map(float, joints)),
                position_error,
                rotation_error,
            )
        )
        reference = joints

    split = 1 + len(geometry.feed_offsets_m)
    return RightArmGraspPlan(
        tuple(map(float, object_center)),
        tuple(map(float, grasp_ee)),
        tuple(waypoints[:split]),
        tuple(waypoints[split:]),
        float(slide_position_m),
    )
