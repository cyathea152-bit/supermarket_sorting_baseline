"""Validation wrapper for legacy inverse-kinematics solver output."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Iterable

import numpy as np


@dataclass(frozen=True)
class KinematicsResult:
    success: bool
    joint_positions: tuple[float, ...] = ()
    reason: str = ""
    diagnostics: dict[str, Any] = field(default_factory=dict)


def validate_ik_solutions(
    solutions: object,
    expected_joint_count: int,
    joint_limits: Iterable[tuple[float, float]],
) -> KinematicsResult:
    limits = tuple((float(low), float(high)) for low, high in joint_limits)
    if expected_joint_count <= 0:
        raise ValueError("expected_joint_count must be positive")
    if len(limits) != expected_joint_count:
        raise ValueError("joint_limits length must match expected_joint_count")
    if solutions is None:
        return KinematicsResult(False, reason="ik_returned_none")
    try:
        array = np.asarray(solutions, dtype=float)
    except (TypeError, ValueError) as exc:
        return KinematicsResult(False, reason="ik_result_not_numeric", diagnostics={"error": str(exc)})
    if array.size == 0:
        return KinematicsResult(False, reason="ik_returned_empty")
    candidate = array if array.ndim == 1 else array[0]
    candidate = np.ravel(candidate)
    if candidate.size != expected_joint_count:
        return KinematicsResult(
            False,
            reason="wrong_joint_count",
            diagnostics={"expected": expected_joint_count, "actual": int(candidate.size)},
        )
    if not np.all(np.isfinite(candidate)):
        return KinematicsResult(False, reason="non_finite_joint_position")
    violations = [
        index
        for index, (value, (low, high)) in enumerate(zip(candidate, limits))
        if value < low or value > high
    ]
    if violations:
        return KinematicsResult(
            False,
            reason="joint_limit_violation",
            diagnostics={"joint_indices": violations},
        )
    return KinematicsResult(
        True,
        joint_positions=tuple(float(value) for value in candidate),
        reason="ok",
    )


def joint_positions_or_none(result: KinematicsResult) -> tuple[float, ...] | None:
    """Return publishable positions only for a validated successful result."""

    return result.joint_positions if result.success else None

