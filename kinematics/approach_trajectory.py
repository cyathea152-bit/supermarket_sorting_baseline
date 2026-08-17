"""Deterministic multi-seed IK and whole-trajectory admission for shelf grasping."""

from __future__ import annotations

import math
from typing import Iterable, Sequence

import numpy as np

from core.kinematics_result import validate_ik_solutions
from kinematics.mmk2_kdl import MMK2Kdl
from manipulation import GripperGeometry


DEFAULT_MAXIMUM_JOINT_DELTA_RAD = 0.65
DEFAULT_FK_POSITION_TOLERANCE_M = 2.0e-4
DEFAULT_FK_ORIENTATION_TOLERANCE_RAD = 2.0e-4


def rotation_residual_rad(target: np.ndarray, actual: np.ndarray) -> float:
    relative = np.asarray(target, dtype=float).T @ np.asarray(actual, dtype=float)
    cosine = float(np.clip((np.trace(relative) - 1.0) * 0.5, -1.0, 1.0))
    return float(math.acos(cosine))


def ee_target_with_orientation(
    geometry: GripperGeometry,
    grasp_center: Iterable[float],
    orientation: np.ndarray,
) -> np.ndarray:
    center = np.asarray(tuple(grasp_center), dtype=float)
    rotation = np.asarray(orientation, dtype=float)
    if center.shape != (3,) or not np.all(np.isfinite(center)):
        raise ValueError("grasp center must contain three finite values")
    if rotation.shape != (3, 3) or not np.all(np.isfinite(rotation)):
        raise ValueError("tool orientation must be finite 3x3")
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6):
        raise ValueError("tool orientation must be orthonormal")
    if not math.isclose(float(np.linalg.det(rotation)), 1.0, abs_tol=1e-6):
        raise ValueError("tool orientation must be a proper rotation")
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = center - rotation @ geometry.ee_to_grasp_center
    return transform


def orientation_preserves_grasp_geometry(
    geometry: GripperGeometry,
    grasp_center: Iterable[float],
    orientation: np.ndarray,
    *,
    reference_orientation: np.ndarray | None = None,
    maximum_rotation_delta_rad: float = math.radians(6.0),
) -> bool:
    try:
        target = ee_target_with_orientation(geometry, grasp_center, orientation)
    except ValueError:
        return False
    center = np.asarray(tuple(grasp_center), dtype=float)
    if not np.allclose(geometry.grasp_center_from_ee(target), center, atol=1e-9):
        return False
    left, right = geometry.finger_inner_positions(target)
    half_opening = 0.5 * geometry.effective_grasp_width - geometry.finger_inner_offset
    if not np.allclose((left + right) * 0.5, center, atol=1e-9):
        return False
    if not math.isclose(float(np.linalg.norm(right - left)), 2.0 * half_opening, abs_tol=1e-9):
        return False
    if reference_orientation is None:
        return True
    reference = np.asarray(reference_orientation, dtype=float)
    if reference.shape != (3, 3):
        return False
    return rotation_residual_rad(reference, np.asarray(orientation, dtype=float)) <= maximum_rotation_delta_rad


def trajectory_joint_commands_or_none(result: dict) -> tuple[tuple[float, ...], ...] | None:
    waypoints = result.get("waypoints")
    if not result.get("admitted") or not isinstance(waypoints, list) or not waypoints:
        return None
    if any(not waypoint.get("success") for waypoint in waypoints):
        return None
    commands = tuple(
        tuple(float(value) for value in waypoint.get("joint_solution", ()))
        for waypoint in waypoints
    )
    if any(len(command) != 7 for command in commands):
        return None
    return commands


def deterministic_spine_candidates(
    current_height: float,
    limits: Sequence[float],
    *,
    local_half_range_m: float = 0.20,
    step_m: float = 0.02,
    include_full_range: bool = False,
) -> tuple[float, ...]:
    low, high = map(float, limits)
    if not low <= current_height <= high:
        raise ValueError("current spine height is outside model limits")
    if local_half_range_m <= 0.0 or step_m <= 0.0:
        raise ValueError("spine scan range and step must be positive")
    start = max(low, current_height - local_half_range_m)
    stop = min(high, current_height + local_half_range_m)
    values = list(np.arange(start, stop + step_m * 0.25, step_m, dtype=float))
    values.append(float(current_height))
    if include_full_range:
        values.extend(np.linspace(low, high, 20, dtype=float))
    clipped = {float(np.clip(value, low, high)) for value in values}
    return tuple(sorted(clipped, key=lambda value: (abs(value - current_height), value)))


def _axis_rotation(axis: int, angle: float) -> np.ndarray:
    cosine, sine = math.cos(angle), math.sin(angle)
    if axis == 0:
        return np.asarray([[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]])
    if axis == 1:
        return np.asarray([[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]])
    if axis == 2:
        return np.asarray([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]])
    raise ValueError("rotation axis must be 0, 1, or 2")


def deterministic_orientation_candidates(
    reference: np.ndarray,
    *,
    angle_degrees: Sequence[float] = (3.0, 5.0),
) -> tuple[dict, ...]:
    rotation = np.asarray(reference, dtype=float)
    if rotation.shape != (3, 3):
        raise ValueError("reference orientation must be 3x3")
    candidates = [{"name": "configured", "rpy_delta_deg": [0.0, 0.0, 0.0], "orientation": rotation}]
    labels = ("roll", "pitch", "yaw")
    for degrees in angle_degrees:
        angle = math.radians(float(degrees))
        for axis, label in enumerate(labels):
            for sign in (-1.0, 1.0):
                delta = sign * angle
                rpy = [0.0, 0.0, 0.0]
                rpy[axis] = math.degrees(delta)
                candidates.append({
                    "name": f"{label}_{rpy[axis]:+.1f}deg",
                    "rpy_delta_deg": rpy,
                    "orientation": rotation @ _axis_rotation(axis, delta),
                })
    for pitch_degrees in (-3.0, 3.0):
        for yaw_degrees in (-3.0, 3.0):
            orientation = (
                rotation
                @ _axis_rotation(1, math.radians(pitch_degrees))
                @ _axis_rotation(2, math.radians(yaw_degrees))
            )
            candidates.append({
                "name": f"pitch_{pitch_degrees:+.1f}_yaw_{yaw_degrees:+.1f}deg",
                "rpy_delta_deg": [0.0, pitch_degrees, yaw_degrees],
                "orientation": orientation,
            })
    return tuple(candidates)


class MultiSeedIKSolver:
    def __init__(
        self,
        kdl: MMK2Kdl | None = None,
        *,
        maximum_joint_delta_rad: float = DEFAULT_MAXIMUM_JOINT_DELTA_RAD,
        fk_position_tolerance_m: float = DEFAULT_FK_POSITION_TOLERANCE_M,
        fk_orientation_tolerance_rad: float = DEFAULT_FK_ORIENTATION_TOLERANCE_RAD,
    ) -> None:
        if maximum_joint_delta_rad <= 0.0:
            raise ValueError("maximum joint delta must be positive")
        self.kdl = kdl or MMK2Kdl()
        self.maximum_joint_delta_rad = float(maximum_joint_delta_rad)
        self.fk_position_tolerance_m = float(fk_position_tolerance_m)
        self.fk_orientation_tolerance_rad = float(fk_orientation_tolerance_rad)
        self.joint_limits = (
            tuple(map(float, self.kdl.spine.joint_limits)),
            *(tuple(map(float, limit)) for limit in self.kdl.right_arm.dh.joints_limit),
        )

    def _model_seed(self, spine_height: float, fraction: float) -> np.ndarray:
        arm = [low + fraction * (high - low) for low, high in self.joint_limits[1:]]
        return np.asarray([spine_height, *arm], dtype=float)

    def seeds(
        self,
        *,
        spine_height: float,
        current_joint_state: Iterable[float],
        previous_solution: Iterable[float] | None,
    ) -> tuple[tuple[str, np.ndarray], ...]:
        current = np.asarray(tuple(current_joint_state), dtype=float)
        if current.shape != (7,) or not np.all(np.isfinite(current)):
            raise ValueError("current joint state must contain seven finite values")
        candidates: list[tuple[str, np.ndarray]] = []
        if previous_solution is not None:
            previous = np.asarray(tuple(previous_solution), dtype=float)
            if previous.shape != (7,) or not np.all(np.isfinite(previous)):
                raise ValueError("previous solution must contain seven finite values")
            candidates.append(("previous_solution", previous.copy()))
        candidates.extend([
            ("current_joint_state", current.copy()),
            ("model_midpoint", self._model_seed(spine_height, 0.50)),
            ("model_lower_quartile", self._model_seed(spine_height, 0.25)),
            ("model_upper_quartile", self._model_seed(spine_height, 0.75)),
        ])
        unique: list[tuple[str, np.ndarray]] = []
        for name, seed in candidates:
            seed[0] = spine_height
            if any(np.allclose(seed, existing, atol=1e-9) for _, existing in unique):
                continue
            unique.append((name, seed))
        return tuple(unique)

    def _candidate_metrics(
        self,
        target: np.ndarray,
        candidate: np.ndarray,
        previous_solution: np.ndarray | None,
    ) -> dict:
        _, actual = self.kdl.forward_kinematics(candidate, index="right")
        position_residual = float(np.linalg.norm(target[:3, 3] - actual[:3, 3]))
        orientation_residual = rotation_residual_rad(target[:3, :3], actual[:3, :3])
        margins = [
            min(float(value) - low, high - float(value))
            for value, (low, high) in zip(candidate, self.joint_limits)
        ]
        delta = (
            None
            if previous_solution is None
            else np.abs(candidate - previous_solution)
        )
        return {
            "joint_margin_to_limits": margins,
            "minimum_joint_margin": float(min(margins)),
            "fk_position_residual_m": position_residual,
            "fk_orientation_residual_rad": orientation_residual,
            "joint_delta": None if delta is None else delta.tolist(),
            "maximum_joint_delta": None if delta is None else float(np.max(delta[1:])),
            "worst_joint": None if delta is None else int(np.argmax(delta[1:]) + 1),
        }

    def solve(
        self,
        target: np.ndarray,
        *,
        spine_height: float,
        current_joint_state: Iterable[float],
        previous_solution: Iterable[float] | None = None,
    ) -> dict:
        target = np.asarray(target, dtype=float)
        if target.shape != (4, 4) or not np.all(np.isfinite(target)):
            raise ValueError("IK target must be a finite 4x4 transform")
        previous = (
            None
            if previous_solution is None
            else np.asarray(tuple(previous_solution), dtype=float)
        )
        attempts = []
        accepted = []
        for seed_name, seed in self.seeds(
            spine_height=spine_height,
            current_joint_state=current_joint_state,
            previous_solution=previous_solution,
        ):
            raw = self.kdl.inverse_kinematics(
                T_left=None,
                T_right=target,
                ref_pos=seed,
                target_height=spine_height,
            )
            if raw is None:
                attempts.append({"seed": seed_name, "seed_values": seed.tolist(), "accepted": False, "reason": "ik_returned_none"})
                continue
            array = np.asarray(raw, dtype=float)
            rows = array.reshape(1, -1) if array.ndim == 1 else array
            if rows.size == 0:
                attempts.append({"seed": seed_name, "seed_values": seed.tolist(), "accepted": False, "reason": "ik_returned_empty"})
                continue
            for candidate_index, row in enumerate(rows):
                validated = validate_ik_solutions([row], 7, self.joint_limits)
                attempt = {
                    "seed": seed_name,
                    "seed_values": seed.tolist(),
                    "candidate_index": candidate_index,
                    "accepted": False,
                    "reason": validated.reason,
                }
                if not validated.success:
                    attempts.append(attempt)
                    continue
                candidate = np.asarray(validated.joint_positions, dtype=float)
                metrics = self._candidate_metrics(target, candidate, previous)
                attempt.update(metrics)
                if metrics["fk_position_residual_m"] > self.fk_position_tolerance_m:
                    attempt["reason"] = "fk_position_residual_exceeded"
                    attempts.append(attempt)
                    continue
                if metrics["fk_orientation_residual_rad"] > self.fk_orientation_tolerance_rad:
                    attempt["reason"] = "fk_orientation_residual_exceeded"
                    attempts.append(attempt)
                    continue
                if (
                    previous is not None
                    and metrics["maximum_joint_delta"] > self.maximum_joint_delta_rad
                ):
                    attempt["reason"] = "joint_jump_exceeded"
                    attempts.append(attempt)
                    continue
                attempt.update({"accepted": True, "reason": "ok", "joint_solution": candidate.tolist()})
                attempts.append(attempt)
                accepted.append((candidate, seed_name, metrics))
        if not accepted:
            reasons = [attempt["reason"] for attempt in attempts]
            reason = "joint_jump_exceeded" if "joint_jump_exceeded" in reasons else "no_valid_ik_candidate"
            return {
                "success": False,
                "reason": reason,
                "joint_solution": [],
                "seed_used": None,
                "attempts": attempts,
            }
        accepted.sort(
            key=lambda item: (
                -item[2]["minimum_joint_margin"],
                math.inf if item[2]["maximum_joint_delta"] is None else item[2]["maximum_joint_delta"],
                item[2]["fk_position_residual_m"] + item[2]["fk_orientation_residual_rad"],
            )
        )
        solution, seed_name, metrics = accepted[0]
        return {
            "success": True,
            "reason": "ok",
            "joint_solution": solution.tolist(),
            "seed_used": seed_name,
            **metrics,
            "attempts": attempts,
        }

    def solve_trajectory(
        self,
        targets: Sequence[np.ndarray],
        *,
        spine_height: float,
        current_joint_state: Iterable[float],
        waypoint_metadata: Sequence[dict] | None = None,
    ) -> dict:
        metadata = waypoint_metadata or tuple({} for _ in targets)
        if len(metadata) != len(targets):
            raise ValueError("waypoint metadata length must match targets")
        results = []
        previous = None
        for index, (target, extra) in enumerate(zip(targets, metadata)):
            result = self.solve(
                target,
                spine_height=spine_height,
                current_joint_state=current_joint_state,
                previous_solution=previous,
            )
            result = {
                "index": index,
                "target_ee_pose": np.asarray(target, dtype=float).tolist(),
                **dict(extra),
                **result,
            }
            results.append(result)
            if result["success"]:
                previous = result["joint_solution"]
        all_reachable = bool(results) and all(result["success"] for result in results)
        deltas = [
            (result.get("maximum_joint_delta"), result.get("worst_joint"))
            for result in results[1:]
            if result["success"] and result.get("maximum_joint_delta") is not None
        ]
        maximum_delta, worst_joint = max(deltas, default=(0.0, None), key=lambda value: value[0])
        margins = [result["minimum_joint_margin"] for result in results if result["success"]]
        residuals = [
            max(result["fk_position_residual_m"], result["fk_orientation_residual_rad"])
            for result in results if result["success"]
        ]
        return {
            "admitted": all_reachable and len(results) == len(targets),
            "reason": "TRAJECTORY_ADMISSION_PASS" if all_reachable else "TRAJECTORY_INCOMPLETE_OR_UNREACHABLE",
            "spine_height": float(spine_height),
            "all_waypoints_checked": len(results) == len(targets),
            "waypoints": results,
            "minimum_joint_margin": None if not margins else float(min(margins)),
            "maximum_joint_delta": float(maximum_delta),
            "worst_joint": worst_joint,
            "maximum_fk_residual": None if not residuals else float(max(residuals)),
        }


class ApproachTrajectoryPlanner:
    def __init__(
        self,
        geometry: GripperGeometry,
        solver: MultiSeedIKSolver | None = None,
    ) -> None:
        self.geometry = geometry
        self.solver = solver or MultiSeedIKSolver()

    @staticmethod
    def _score(result: dict) -> tuple:
        return (
            0 if result["admitted"] else 1,
            -(result["minimum_joint_margin"] if result["minimum_joint_margin"] is not None else -math.inf),
            result["maximum_joint_delta"],
            result["maximum_fk_residual"] if result["maximum_fk_residual"] is not None else math.inf,
        )

    def evaluate(
        self,
        *,
        name: str,
        grasp_centers: Sequence[Iterable[float]],
        orientation: np.ndarray,
        spine_height: float,
        current_joint_state: Iterable[float],
        waypoint_metadata: Sequence[dict],
        expected_final_grasp_center: Iterable[float] | None = None,
    ) -> dict:
        centers = [np.asarray(tuple(center), dtype=float) for center in grasp_centers]
        targets = [ee_target_with_orientation(self.geometry, center, orientation) for center in centers]
        result = self.solver.solve_trajectory(
            targets,
            spine_height=spine_height,
            current_joint_state=current_joint_state,
            waypoint_metadata=waypoint_metadata,
        )
        expected_final = (
            centers[-1]
            if expected_final_grasp_center is None
            else np.asarray(tuple(expected_final_grasp_center), dtype=float)
        )
        final_preserved = bool(centers) and np.allclose(
            centers[-1], expected_final, atol=1e-9
        )
        return {
            "name": name,
            "orientation": np.asarray(orientation, dtype=float).tolist(),
            "grasp_centers": [center.tolist() for center in centers],
            "final_grasp_center_preserved": final_preserved,
            **result,
        }

    @staticmethod
    def trajectory_templates(desired_grasp_center: Iterable[float]) -> tuple[dict, ...]:
        final = np.asarray(tuple(desired_grasp_center), dtype=float)
        original_offsets = (-0.15, -0.12, -0.09, -0.035, 0.0)
        retimed_offsets = (-0.15, -0.11, -0.07, -0.03, 0.0)
        arc_offsets = (-0.15, -0.12, -0.09, -0.06, -0.03, 0.0)
        arc_heights = (0.030, 0.030, 0.025, 0.015, 0.005, 0.0)

        def straight(offsets):
            return [final + np.asarray([offset, 0.0, 0.0]) for offset in offsets]

        arc = [
            final + np.asarray([offset, 0.0, height])
            for offset, height in zip(arc_offsets, arc_heights)
        ]
        return (
            {
                "name": "original_straight",
                "centers": straight(original_offsets),
                "metadata": [{"forward_offset_m": value, "vertical_clearance_m": 0.0} for value in original_offsets],
                "shelf_clearance_rule": "monotonic_forward_no_lateral_excursion",
            },
            {
                "name": "retimed_straight",
                "centers": straight(retimed_offsets),
                "metadata": [{"forward_offset_m": value, "vertical_clearance_m": 0.0} for value in retimed_offsets],
                "shelf_clearance_rule": "monotonic_forward_no_lateral_excursion",
            },
            {
                "name": "elevated_monotonic_arc",
                "centers": arc,
                "metadata": [
                    {"forward_offset_m": offset, "vertical_clearance_m": height}
                    for offset, height in zip(arc_offsets, arc_heights)
                ],
                "shelf_clearance_rule": "monotonic_forward_nonnegative_vertical_clearance_no_lateral_excursion",
            },
        )

    def plan(
        self,
        *,
        desired_grasp_center: Iterable[float],
        current_joint_state: Iterable[float],
        configured_orientation: np.ndarray,
        current_spine_height: float,
    ) -> dict:
        desired = np.asarray(tuple(desired_grasp_center), dtype=float)
        templates = self.trajectory_templates(desired)
        original = templates[0]
        local_spines = deterministic_spine_candidates(
            current_spine_height,
            self.solver.kdl.spine.joint_limits,
        )
        spine_results = [
            self.evaluate(
                name=original["name"],
                grasp_centers=original["centers"],
                orientation=configured_orientation,
                spine_height=height,
                current_joint_state=current_joint_state,
                waypoint_metadata=original["metadata"],
                expected_final_grasp_center=desired,
            )
            for height in local_spines
        ]
        admitted_spine = [result for result in spine_results if result["admitted"]]
        full_range_used = False
        if not admitted_spine:
            full_range_used = True
            full_spines = deterministic_spine_candidates(
                current_spine_height,
                self.solver.kdl.spine.joint_limits,
                include_full_range=True,
            )
            known = {result["spine_height"] for result in spine_results}
            for height in full_spines:
                if height in known:
                    continue
                spine_results.append(self.evaluate(
                    name=original["name"],
                    grasp_centers=original["centers"],
                    orientation=configured_orientation,
                    spine_height=height,
                    current_joint_state=current_joint_state,
                    waypoint_metadata=original["metadata"],
                    expected_final_grasp_center=desired,
                ))
            admitted_spine = [result for result in spine_results if result["admitted"]]
        orientation_results = []
        trajectory_results = []
        base_standoff_results = []
        best = min(admitted_spine, key=self._score) if admitted_spine else None
        if best is None:
            for candidate in deterministic_orientation_candidates(configured_orientation):
                orientation = candidate["orientation"]
                if not orientation_preserves_grasp_geometry(
                    self.geometry,
                    desired,
                    orientation,
                    reference_orientation=configured_orientation,
                ):
                    continue
                candidate_runs = [
                    self.evaluate(
                        name=original["name"],
                        grasp_centers=original["centers"],
                        orientation=orientation,
                        spine_height=height,
                        current_joint_state=current_joint_state,
                        waypoint_metadata=original["metadata"],
                        expected_final_grasp_center=desired,
                    )
                    for height in local_spines
                ]
                candidate_best = min(candidate_runs, key=self._score)
                orientation_results.append({
                    "candidate": candidate["name"],
                    "rpy_delta_deg": candidate["rpy_delta_deg"],
                    "orientation": orientation.tolist(),
                    "best_spine_result": candidate_best,
                    "reachable_waypoint_count": max(
                        sum(waypoint["success"] for waypoint in run["waypoints"])
                        for run in candidate_runs
                    ),
                })
                admitted = [run for run in candidate_runs if run["admitted"]]
                if admitted:
                    candidate_admitted = min(admitted, key=self._score)
                    if best is None or self._score(candidate_admitted) < self._score(best):
                        best = candidate_admitted
        if best is None:
            for template in templates[1:]:
                for height in local_spines:
                    result = self.evaluate(
                        name=template["name"],
                        grasp_centers=template["centers"],
                        orientation=configured_orientation,
                        spine_height=height,
                        current_joint_state=current_joint_state,
                        waypoint_metadata=template["metadata"],
                        expected_final_grasp_center=desired,
                    )
                    result["shelf_clearance_rule"] = template["shelf_clearance_rule"]
                    result["final_grasp_center_preserved"] = np.allclose(
                        np.asarray(result["grasp_centers"][-1]), desired, atol=1e-9
                    )
                    trajectory_results.append(result)
            admitted = [result for result in trajectory_results if result["admitted"] and result["final_grasp_center_preserved"]]
            if admitted:
                best = min(admitted, key=self._score)
        if best is None:
            for base_forward_adjustment in (0.02, 0.04, 0.06, 0.08, 0.10, 0.12):
                adjusted_desired = desired - np.asarray(
                    [base_forward_adjustment, 0.0, 0.0], dtype=float
                )
                adjusted_template = self.trajectory_templates(adjusted_desired)[0]
                for height in local_spines:
                    result = self.evaluate(
                        name="base_standoff_adjusted_original_straight",
                        grasp_centers=adjusted_template["centers"],
                        orientation=configured_orientation,
                        spine_height=height,
                        current_joint_state=current_joint_state,
                        waypoint_metadata=adjusted_template["metadata"],
                        expected_final_grasp_center=adjusted_desired,
                    )
                    result["required_base_forward_adjustment_m"] = float(
                        base_forward_adjustment
                    )
                    result["world_object_center_changed"] = False
                    result["current_frame_desired_grasp_center"] = desired.tolist()
                    result["adjusted_base_frame_desired_grasp_center"] = (
                        adjusted_desired.tolist()
                    )
                    base_standoff_results.append(result)
            admitted = [
                result
                for result in base_standoff_results
                if result["admitted"] and result["final_grasp_center_preserved"]
            ]
            if admitted:
                best = min(
                    admitted,
                    key=lambda result: (
                        result["required_base_forward_adjustment_m"],
                        *self._score(result),
                    ),
                )
        return {
            "trajectory_admission": "PASS" if best is not None else "FAIL",
            "desired_final_grasp_center": desired.tolist(),
            "configured_orientation": np.asarray(configured_orientation, dtype=float).tolist(),
            "spine_scan": {
                "full_range_fallback_used": full_range_used,
                "candidates": spine_results,
            },
            "orientation_scan": orientation_results,
            "approach_path_scan": trajectory_results,
            "base_standoff_scan": base_standoff_results,
            "best_trajectory": best,
        }
