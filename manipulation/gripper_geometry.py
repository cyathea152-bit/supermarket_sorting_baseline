"""Explicit gripper geometry and safety gates for public-vision grasping."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from pathlib import Path
from typing import Iterable

import numpy as np
import yaml


DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config" / "gripper_geometry.yaml"


def _finite_vector(value: Iterable[float], size: int, name: str) -> np.ndarray:
    result = np.asarray(tuple(value), dtype=float)
    if result.shape != (size,) or not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must contain {size} finite values")
    return result


@dataclass(frozen=True)
class GripperGeometry:
    ee_to_grasp_center_x: float
    ee_to_grasp_center_y: float
    ee_to_grasp_center_z: float
    finger_length: float
    finger_inner_offset: float
    effective_grasp_width: float
    tool_orientation: tuple[tuple[float, float, float], ...]

    def __post_init__(self) -> None:
        offsets = (
            self.ee_to_grasp_center_x,
            self.ee_to_grasp_center_y,
            self.ee_to_grasp_center_z,
        )
        if any(not math.isfinite(float(value)) for value in offsets):
            raise ValueError("EE-to-grasp-center offset must be finite")
        dimensions = (
            self.finger_length,
            self.finger_inner_offset,
            self.effective_grasp_width,
        )
        if any(not math.isfinite(float(value)) or value < 0.0 for value in dimensions):
            raise ValueError("gripper dimensions must be finite and non-negative")
        if self.finger_length <= 0.0 or self.effective_grasp_width <= 0.0:
            raise ValueError("finger length and grasp width must be positive")
        if 2.0 * self.finger_inner_offset >= self.effective_grasp_width:
            raise ValueError("finger inner offset must leave a positive grasp opening")
        rotation = self.rotation_matrix
        if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5):
            raise ValueError("tool orientation must be orthonormal")
        if not math.isclose(float(np.linalg.det(rotation)), 1.0, abs_tol=1e-5):
            raise ValueError("tool orientation must be a proper rotation")

    @classmethod
    def load(cls, path: str | Path | None = None) -> "GripperGeometry":
        payload = _load_payload(path)
        raw = payload.get("gripper_geometry")
        if not isinstance(raw, dict):
            raise ValueError("gripper_geometry mapping is required")
        values = dict(raw)
        orientation = np.asarray(values.get("tool_orientation"), dtype=float)
        if orientation.shape != (3, 3):
            raise ValueError("tool_orientation must be 3x3")
        values["tool_orientation"] = tuple(tuple(map(float, row)) for row in orientation)
        return cls(**values)

    @property
    def rotation_matrix(self) -> np.ndarray:
        return np.asarray(self.tool_orientation, dtype=float)

    @property
    def ee_to_grasp_center(self) -> np.ndarray:
        return np.asarray([
            self.ee_to_grasp_center_x,
            self.ee_to_grasp_center_y,
            self.ee_to_grasp_center_z,
        ], dtype=float)

    def grasp_center_from_ee(self, ee_transform: np.ndarray) -> np.ndarray:
        transform = _valid_transform(ee_transform)
        return transform[:3, 3] + transform[:3, :3] @ self.ee_to_grasp_center

    def ee_target_from_grasp_center(self, grasp_center: Iterable[float]) -> np.ndarray:
        center = _finite_vector(grasp_center, 3, "grasp center")
        transform = np.eye(4)
        transform[:3, :3] = self.rotation_matrix
        transform[:3, 3] = center - self.rotation_matrix @ self.ee_to_grasp_center
        return transform

    def finger_inner_positions(self, ee_transform: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        transform = _valid_transform(ee_transform)
        center = self.grasp_center_from_ee(transform)
        lateral_axis = transform[:3, 1]
        half_opening = 0.5 * self.effective_grasp_width - self.finger_inner_offset
        return center - half_opening * lateral_axis, center + half_opening * lateral_axis


class PreCloseAlignmentStatus(str, Enum):
    ALIGNED = "ALIGNED"
    MISALIGNED = "MISALIGNED"
    UNCERTAIN = "UNCERTAIN"


@dataclass(frozen=True)
class PreCloseAlignmentResult:
    status: PreCloseAlignmentStatus
    lateral_error_m: float
    depth_error_m: float
    height_error_m: float
    object_center: tuple[float, float, float] | None
    predicted_grasp_center: tuple[float, float, float] | None
    reason: str

    @property
    def permits_close(self) -> bool:
        return self.status is PreCloseAlignmentStatus.ALIGNED


class PreCloseAlignmentCheck:
    def __init__(
        self,
        geometry: GripperGeometry,
        *,
        maximum_lateral_error_m: float,
        maximum_depth_error_m: float,
        maximum_height_error_m: float,
        maximum_evidence_age_sec: float,
    ) -> None:
        if not isinstance(geometry, GripperGeometry):
            raise TypeError("geometry must be GripperGeometry")
        thresholds = (
            maximum_lateral_error_m,
            maximum_depth_error_m,
            maximum_height_error_m,
            maximum_evidence_age_sec,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in thresholds):
            raise ValueError("pre-close thresholds must be finite and positive")
        self.geometry = geometry
        self.maximum_lateral_error_m = float(maximum_lateral_error_m)
        self.maximum_depth_error_m = float(maximum_depth_error_m)
        self.maximum_height_error_m = float(maximum_height_error_m)
        self.maximum_evidence_age_sec = float(maximum_evidence_age_sec)

    @classmethod
    def load(cls, geometry: GripperGeometry, path: str | Path | None = None) -> "PreCloseAlignmentCheck":
        payload = _load_payload(path)
        raw = payload.get("preclose_alignment")
        if not isinstance(raw, dict):
            raise ValueError("preclose_alignment mapping is required")
        return cls(geometry, **raw)

    def evaluate(
        self,
        *,
        object_center: Iterable[float] | None,
        ee_transform: np.ndarray | None,
        object_timestamp: float | None,
        evidence_timestamp: float,
    ) -> PreCloseAlignmentResult:
        if (
            object_center is None
            or ee_transform is None
            or object_timestamp is None
            or not math.isfinite(evidence_timestamp)
            or not math.isfinite(object_timestamp)
            or abs(evidence_timestamp - object_timestamp) > self.maximum_evidence_age_sec
        ):
            return PreCloseAlignmentResult(
                PreCloseAlignmentStatus.UNCERTAIN,
                math.inf,
                math.inf,
                math.inf,
                None,
                None,
                "PRECLOSE_PUBLIC_EVIDENCE_UNAVAILABLE_OR_STALE",
            )
        try:
            object_xyz = _finite_vector(object_center, 3, "object center")
            transform = _valid_transform(ee_transform)
        except ValueError:
            return PreCloseAlignmentResult(
                PreCloseAlignmentStatus.UNCERTAIN,
                math.inf,
                math.inf,
                math.inf,
                None,
                None,
                "PRECLOSE_PUBLIC_EVIDENCE_INVALID",
            )
        predicted = self.geometry.grasp_center_from_ee(transform)
        error_tool = transform[:3, :3].T @ (object_xyz - predicted)
        depth_error = float(error_tool[0])
        lateral_error = float(error_tool[1])
        height_error = float(error_tool[2])
        within_width = (
            abs(lateral_error) + self.geometry.finger_inner_offset
            < 0.5 * self.geometry.effective_grasp_width
        )
        aligned = (
            abs(lateral_error) <= self.maximum_lateral_error_m
            and abs(depth_error) <= self.maximum_depth_error_m
            and abs(height_error) <= self.maximum_height_error_m
            and within_width
        )
        return PreCloseAlignmentResult(
            PreCloseAlignmentStatus.ALIGNED if aligned else PreCloseAlignmentStatus.MISALIGNED,
            lateral_error,
            depth_error,
            height_error,
            tuple(map(float, object_xyz)),
            tuple(map(float, predicted)),
            "PRECLOSE_OBJECT_CENTERED_BETWEEN_FINGERS" if aligned else "PRECLOSE_ALIGNMENT_OUTSIDE_LIMITS",
        )


class ObjectDisplacementStatus(str, Enum):
    STABLE = "STABLE"
    DISPLACED = "DISPLACED"
    UNCERTAIN = "UNCERTAIN"


@dataclass(frozen=True)
class ObjectDisplacementResult:
    status: ObjectDisplacementStatus
    displacement_m: float
    reason: str

    @property
    def aborts_close(self) -> bool:
        return self.status is not ObjectDisplacementStatus.STABLE


class ObjectDisplacementGuard:
    def __init__(self, *, maximum_displacement_m: float, maximum_evidence_age_sec: float) -> None:
        if any(
            not math.isfinite(value) or value <= 0.0
            for value in (maximum_displacement_m, maximum_evidence_age_sec)
        ):
            raise ValueError("displacement thresholds must be finite and positive")
        self.maximum_displacement_m = float(maximum_displacement_m)
        self.maximum_evidence_age_sec = float(maximum_evidence_age_sec)
        self.reference: np.ndarray | None = None
        self.last_object: np.ndarray | None = None
        self.last_timestamp: float | None = None
        self.displaced = False
        self.maximum_observed_displacement_m = 0.0

    @classmethod
    def load(cls, path: str | Path | None = None) -> "ObjectDisplacementGuard":
        payload = _load_payload(path)
        raw = payload.get("object_displacement_guard")
        if not isinstance(raw, dict):
            raise ValueError("object_displacement_guard mapping is required")
        return cls(**raw)

    def arm(self, reference: Iterable[float], *, timestamp: float) -> None:
        if not math.isfinite(timestamp) or timestamp < 0.0:
            raise ValueError("reference timestamp must be finite and non-negative")
        self.reference = _finite_vector(reference, 3, "reference object center")
        self.last_object = self.reference.copy()
        self.last_timestamp = float(timestamp)
        self.displaced = False
        self.maximum_observed_displacement_m = 0.0

    def observe(self, object_center: Iterable[float], *, timestamp: float) -> ObjectDisplacementResult:
        if self.reference is None:
            return ObjectDisplacementResult(
                ObjectDisplacementStatus.UNCERTAIN, math.inf, "DISPLACEMENT_GUARD_NOT_ARMED"
            )
        if not math.isfinite(timestamp) or timestamp < 0.0:
            return ObjectDisplacementResult(
                ObjectDisplacementStatus.UNCERTAIN, math.inf, "DISPLACEMENT_TIMESTAMP_INVALID"
            )
        value = _finite_vector(object_center, 3, "observed object center")
        displacement = float(np.linalg.norm(value - self.reference))
        self.last_object = value
        self.last_timestamp = float(timestamp)
        self.maximum_observed_displacement_m = max(
            self.maximum_observed_displacement_m, displacement
        )
        if displacement > self.maximum_displacement_m:
            self.displaced = True
        return ObjectDisplacementResult(
            ObjectDisplacementStatus.DISPLACED if self.displaced else ObjectDisplacementStatus.STABLE,
            displacement,
            "OBJECT_DISPLACED_DURING_FEED" if self.displaced else "OBJECT_STABLE_DURING_FEED",
        )

    def status(self, *, now: float) -> ObjectDisplacementResult:
        if (
            self.reference is None
            or self.last_timestamp is None
            or not math.isfinite(now)
            or abs(now - self.last_timestamp) > self.maximum_evidence_age_sec
        ):
            return ObjectDisplacementResult(
                ObjectDisplacementStatus.UNCERTAIN,
                self.maximum_observed_displacement_m,
                "DISPLACEMENT_EVIDENCE_UNAVAILABLE_OR_STALE",
            )
        return ObjectDisplacementResult(
            ObjectDisplacementStatus.DISPLACED if self.displaced else ObjectDisplacementStatus.STABLE,
            self.maximum_observed_displacement_m,
            "OBJECT_DISPLACED_DURING_FEED" if self.displaced else "OBJECT_STABLE_DURING_FEED",
        )


def _valid_transform(value: np.ndarray) -> np.ndarray:
    transform = np.asarray(value, dtype=float)
    if transform.shape != (4, 4) or not np.all(np.isfinite(transform)):
        raise ValueError("EE transform must be finite 4x4")
    if not np.allclose(transform[3], [0.0, 0.0, 0.0, 1.0], atol=1e-8):
        raise ValueError("EE transform must be homogeneous")
    if not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-5):
        raise ValueError("EE transform rotation must be orthonormal")
    return transform


def _load_payload(path: str | Path | None) -> dict:
    config_path = Path(path) if path is not None else DEFAULT_CONFIG
    try:
        payload = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"failed to load gripper geometry: {exc}") from exc
    if not isinstance(payload, dict):
        raise ValueError("gripper geometry config must be a mapping")
    return payload
