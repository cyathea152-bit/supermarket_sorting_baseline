"""Frame-safe target snapshots shared by overview and near-field control.

The stable frame used by R1.5 is explicitly named ``odom``.  A target point
expressed in ``base_link`` is valid only at the robot pose at which it was
measured; after base motion, callers may derive a prediction for perception,
but that prediction is deliberately marked as unsuitable for manipulation.
"""

from dataclasses import dataclass, replace
from typing import Optional

import numpy as np


def _finite_vector(value, size: int, name: str) -> np.ndarray:
    vector = np.asarray(value, dtype=float)
    if vector.shape != (size,) or not np.all(np.isfinite(vector)):
        raise ValueError(f"{name} must contain {size} finite values")
    return vector


def validate_transform(transform, name: str = "transform") -> np.ndarray:
    """Return a checked 4x4 rigid transform."""

    matrix = np.asarray(transform, dtype=float)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise ValueError(f"{name} must be a finite 4x4 matrix")
    if not np.allclose(matrix[3], (0.0, 0.0, 0.0, 1.0), atol=1e-9):
        raise ValueError(f"{name} must have a homogeneous final row")
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6):
        raise ValueError(f"{name} rotation must be orthonormal")
    if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6):
        raise ValueError(f"{name} rotation must be right-handed")
    return matrix


def planar_pose_transform(x_m: float, y_m: float, yaw_rad: float) -> np.ndarray:
    """Build ``T_odom_base`` for deterministic frame-math tests."""

    values = _finite_vector((x_m, y_m, yaw_rad), 3, "planar pose")
    cosine, sine = np.cos(values[2]), np.sin(values[2])
    return np.asarray(
        (
            (cosine, -sine, 0.0, values[0]),
            (sine, cosine, 0.0, values[1]),
            (0.0, 0.0, 1.0, 0.0),
            (0.0, 0.0, 0.0, 1.0),
        ),
        dtype=float,
    )


def transform_point(transform, point, transform_name: str = "transform") -> tuple[float, float, float]:
    """Apply a rigid transform to a finite 3D point."""

    matrix = validate_transform(transform, transform_name)
    vector = _finite_vector(point, 3, "point")
    transformed = matrix @ np.concatenate((vector, (1.0,)))
    return tuple(map(float, transformed[:3]))


@dataclass(frozen=True)
class PredictedBaseTarget:
    """Perception-only target prediction after the base pose changes."""

    base_xyz_m: tuple[float, float, float]
    source_frame: str = "odom"
    target_frame: str = "base_link"
    prediction_only: bool = True
    manipulation_allowed: bool = False


@dataclass(frozen=True)
class OdomSearchGuidance:
    """Crash-resume guidance from an already invalidated overview lock.

    It intentionally carries no base-frame point and can only guide perception
    search/reassociation.  A matching live task id and kind are required by
    the controller before it can be activated.
    """

    task_id: str
    kind: str
    odom_xyz_m: tuple[float, float, float]
    confidence: float
    sample_count: int
    position_std_m: tuple[float, float, float]
    max_jump_m: float
    odom_frame: str = "/odom"
    base_frame: str = "base_link"
    valid: bool = True
    old_base_lock_valid: bool = False
    old_base_lock_invalid_reason: str = "BASE_MOVED_AFTER_OVERVIEW_LOCK"
    prediction_only: bool = True
    manipulation_allowed: bool = False

    def invalidate_old_base_lock(self, reason: str) -> "OdomSearchGuidance":
        return self

    def to_dict(self) -> dict:
        return {
            "snapshot_type": "OdomSearchGuidance",
            "stable_frame": self.odom_frame,
            "base_frame": self.base_frame,
            "task_id": self.task_id,
            "kind": self.kind,
            "P_odom_object": self.odom_xyz_m,
            "confidence": self.confidence,
            "sample_count": self.sample_count,
            "position_std_m": self.position_std_m,
            "max_jump_m": self.max_jump_m,
            "valid": self.valid,
            "old_base_lock_valid": self.old_base_lock_valid,
            "old_base_lock_invalid_reason": self.old_base_lock_invalid_reason,
            "prediction_only": self.prediction_only,
            "manipulation_allowed": self.manipulation_allowed,
            "resume_search_only": True,
        }


def odom_search_guidance_from_runtime_evidence(payload) -> OdomSearchGuidance:
    """Validate R1.5 evidence before using it for same-task search recovery."""

    if not isinstance(payload, dict):
        raise ValueError("runtime evidence must be an object")
    overview = payload.get("overview_lock")
    if not isinstance(overview, dict):
        raise ValueError("runtime evidence has no overview_lock")
    task_id = payload.get("task_id")
    kind = payload.get("kind")
    if not isinstance(task_id, str) or not task_id:
        raise ValueError("runtime evidence task_id must be non-empty")
    if not isinstance(kind, str) or not kind:
        raise ValueError("runtime evidence kind must be non-empty")
    odom_point = _finite_vector(overview.get("P_odom_object_m"), 3, "P_odom_object_m")
    std = _finite_vector(overview.get("position_std_m"), 3, "position_std_m")
    numeric = _finite_vector(
        (overview.get("confidence"), overview.get("max_jump_m")),
        2,
        "overview quality",
    )
    sample_count = overview.get("sample_count")
    if not isinstance(sample_count, int) or sample_count < 5:
        raise ValueError("resume overview must have at least five samples")
    if numeric[0] < 0.0 or numeric[1] < 0.0 or np.any(std < 0.0):
        raise ValueError("resume overview quality values must be non-negative")
    return OdomSearchGuidance(
        task_id=task_id,
        kind=kind,
        odom_xyz_m=tuple(map(float, odom_point)),
        confidence=float(numeric[0]),
        sample_count=sample_count,
        position_std_m=tuple(map(float, std)),
        max_jump_m=float(numeric[1]),
    )


@dataclass(frozen=True)
class OdomTargetSnapshot:
    """Overview target frozen in the odom frame before any base approach."""

    task_id: str
    kind: str
    lock_stamp: float
    base_xyz_old_m: tuple[float, float, float]
    t_odom_base_at_lock: tuple[tuple[float, float, float, float], ...]
    odom_xyz_m: tuple[float, float, float]
    confidence: float
    bbox_xyxy: tuple[float, float, float, float]
    rgb_stamp: float
    depth_stamp: float
    joint_stamp: float
    sample_count: int
    position_std_m: tuple[float, float, float]
    max_jump_m: float
    odom_frame: str = "odom"
    base_frame: str = "base_link"
    valid: bool = True
    invalid_reason: Optional[str] = None
    old_base_lock_valid: bool = True
    old_base_lock_invalid_reason: Optional[str] = None

    def invalidate_old_base_lock(self, reason: str) -> "OdomTargetSnapshot":
        if not isinstance(reason, str) or not reason:
            raise ValueError("invalidation reason must be non-empty")
        return replace(
            self,
            old_base_lock_valid=False,
            old_base_lock_invalid_reason=reason,
        )

    def predict_in_base(self, t_odom_base_new) -> PredictedBaseTarget:
        """Re-express the odom point for search guidance, never arm control."""

        transform = validate_transform(t_odom_base_new, "T_odom_base_new")
        predicted = transform_point(
            np.linalg.inv(transform), self.odom_xyz_m, "T_base_odom_new"
        )
        return PredictedBaseTarget(
            base_xyz_m=predicted,
            source_frame=self.odom_frame,
            target_frame=self.base_frame,
        )

    def to_dict(self) -> dict:
        return {
            "snapshot_type": "OdomTargetSnapshot",
            "stable_frame": self.odom_frame,
            "base_frame": self.base_frame,
            "task_id": self.task_id,
            "kind": self.kind,
            "lock_stamp": self.lock_stamp,
            "P_base_object_old": self.base_xyz_old_m,
            "T_odom_base_at_lock": self.t_odom_base_at_lock,
            "P_odom_object": self.odom_xyz_m,
            "confidence": self.confidence,
            "bbox_xyxy": self.bbox_xyxy,
            "rgb_stamp": self.rgb_stamp,
            "depth_stamp": self.depth_stamp,
            "joint_stamp": self.joint_stamp,
            "sample_count": self.sample_count,
            "position_std_m": self.position_std_m,
            "max_jump_m": self.max_jump_m,
            "valid": self.valid,
            "invalid_reason": self.invalid_reason,
            "old_base_lock_valid": self.old_base_lock_valid,
            "old_base_lock_invalid_reason": self.old_base_lock_invalid_reason,
        }


def create_odom_target_snapshot(
    *,
    task_id: str,
    kind: str,
    lock_stamp: float,
    base_xyz_old_m,
    t_odom_base_at_lock,
    confidence: float,
    bbox_xyxy,
    rgb_stamp: float,
    depth_stamp: float,
    joint_stamp: float,
    sample_count: int,
    position_std_m,
    max_jump_m: float,
    odom_frame: str = "odom",
    base_frame: str = "base_link",
) -> OdomTargetSnapshot:
    """Validate lock metadata and freeze the overview target in odom."""

    if not isinstance(task_id, str) or not task_id:
        raise ValueError("task_id must be non-empty")
    if not isinstance(kind, str) or not kind:
        raise ValueError("kind must be non-empty")
    if not isinstance(odom_frame, str) or not odom_frame:
        raise ValueError("odom_frame must be non-empty")
    if not isinstance(base_frame, str) or not base_frame:
        raise ValueError("base_frame must be non-empty")
    numeric = _finite_vector(
        (lock_stamp, confidence, rgb_stamp, depth_stamp, joint_stamp, max_jump_m),
        6,
        "snapshot metadata",
    )
    if numeric[1] < 0.0 or numeric[5] < 0.0:
        raise ValueError("confidence and max_jump_m must be non-negative")
    if not isinstance(sample_count, int) or sample_count < 1:
        raise ValueError("sample_count must be positive")
    base_point = _finite_vector(base_xyz_old_m, 3, "P_base_object_old")
    bbox = _finite_vector(bbox_xyxy, 4, "bbox_xyxy")
    std = _finite_vector(position_std_m, 3, "position_std_m")
    if np.any(std < 0.0):
        raise ValueError("position_std_m must be non-negative")
    transform = validate_transform(t_odom_base_at_lock, "T_odom_base_at_lock")
    odom_point = transform_point(transform, base_point, "T_odom_base_at_lock")

    return OdomTargetSnapshot(
        task_id=task_id,
        kind=kind,
        lock_stamp=float(numeric[0]),
        base_xyz_old_m=tuple(map(float, base_point)),
        t_odom_base_at_lock=tuple(tuple(map(float, row)) for row in transform),
        odom_xyz_m=odom_point,
        confidence=float(numeric[1]),
        bbox_xyxy=tuple(map(float, bbox)),
        rgb_stamp=float(numeric[2]),
        depth_stamp=float(numeric[3]),
        joint_stamp=float(numeric[4]),
        sample_count=sample_count,
        position_std_m=tuple(map(float, std)),
        max_jump_m=float(numeric[5]),
        odom_frame=odom_frame,
        base_frame=base_frame,
    )
