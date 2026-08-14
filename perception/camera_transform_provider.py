"""Client-side MMK2 camera forward kinematics from public joint state.

The returned ``T_base_camera`` follows this convention::

    p_base = T_base_camera @ p_camera

``p_camera`` uses the RGB-D optical coordinates represented by the public
MJCF ``headeye`` site.  The fixed chain is provenance-audited in
``docs/mmk2_camera_fk_provenance.md``.  Runtime inputs are limited to the
three joint positions published on ``/joint_states``.
"""

from collections.abc import Mapping

import numpy as np
from scipy.spatial.transform import Rotation


REQUIRED_JOINT_NAMES = (
    "slide_joint",
    "head_yaw_joint",
    "head_pitch_joint",
)


class CameraTransformError(ValueError):
    """Raised when a camera FK input cannot produce a valid transform."""


def _translation(x: float, y: float, z: float) -> np.ndarray:
    transform = np.eye(4, dtype=float)
    transform[:3, 3] = (x, y, z)
    return transform


def _rotation_matrix(rotation: Rotation) -> np.ndarray:
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rotation.as_matrix()
    return transform


def _euler_xyz(x: float, y: float, z: float) -> np.ndarray:
    return _rotation_matrix(Rotation.from_euler("xyz", (x, y, z)))


def _quaternion_wxyz(w: float, x: float, y: float, z: float) -> np.ndarray:
    quaternion = np.asarray((x, y, z, w), dtype=float)
    norm = float(np.linalg.norm(quaternion))
    if not np.isfinite(norm) or norm <= 0.0:
        raise CameraTransformError("invalid fixed quaternion")
    return _rotation_matrix(Rotation.from_quat(quaternion / norm))


def _axis_angle(axis, angle: float) -> np.ndarray:
    axis_array = np.asarray(axis, dtype=float)
    axis_norm = float(np.linalg.norm(axis_array))
    if not np.isfinite(axis_norm) or axis_norm <= 0.0:
        raise CameraTransformError("invalid joint axis")
    return _rotation_matrix(
        Rotation.from_rotvec(axis_array / axis_norm * float(angle))
    )


def _finite_joint(value, name: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise CameraTransformError(f"invalid joint value: {name}") from exc
    if not np.isfinite(result):
        raise CameraTransformError(f"non-finite joint value: {name}")
    return result


def compute_base_to_camera(
    slide_joint: float,
    head_yaw_joint: float,
    head_pitch_joint: float,
) -> np.ndarray:
    """Return the optical-camera-to-base homogeneous transform.

    The matrix chain is a lightweight transcription of the public MMK2 MJCF
    at commit ``382947967072c3a8197746bbd22a704acca4332a``.  It intentionally
    excludes odometry: moving the robot in the world must not change the
    base-relative camera transform.
    """

    slide = _finite_joint(slide_joint, "slide_joint")
    yaw = _finite_joint(head_yaw_joint, "head_yaw_joint")
    pitch = _finite_joint(head_pitch_joint, "head_pitch_joint")

    transform = np.eye(4, dtype=float)
    transform = transform @ _translation(0.02371, 0.0, 0.0)
    transform = transform @ _translation(0.0, 0.0, 1.311)
    transform = transform @ _translation(0.0, 0.0, -slide)

    transform = transform @ _translation(0.18375, 0.0, 0.023)
    transform = transform @ _euler_xyz(0.0, 0.0, 1.5708)
    transform = transform @ _axis_angle((0.0, 0.0, 1.0), yaw)

    transform = transform @ _translation(0.00099952, 0.000031059, 0.058)
    transform = transform @ _quaternion_wxyz(0.5, -0.5, 0.5, -0.5)
    transform = transform @ _axis_angle((0.0, 0.0, -1.0), pitch)

    transform = transform @ _translation(0.0755, -0.1855, 0.0)
    transform = transform @ _quaternion_wxyz(0.0, 0.70711, 0.0, -0.70711)
    transform = transform @ _translation(-0.035, 0.0, 0.0)
    transform = transform @ _euler_xyz(-0.33, 0.0, 0.0)
    transform = transform @ _euler_xyz(3.1416, 0.0, 0.0)

    if not np.all(np.isfinite(transform)):
        raise CameraTransformError("camera transform contains non-finite values")
    return transform


def compute_from_joint_positions(joint_positions: Mapping[str, float]) -> np.ndarray:
    """Compute ``T_base_camera`` from a name-to-position mapping.

    Missing joints are rejected instead of being silently filled with zero.
    """

    if not isinstance(joint_positions, Mapping):
        raise CameraTransformError("joint positions must be a mapping")
    missing = [name for name in REQUIRED_JOINT_NAMES if name not in joint_positions]
    if missing:
        raise CameraTransformError(f"missing required joints: {', '.join(missing)}")
    return compute_base_to_camera(
        joint_positions["slide_joint"],
        joint_positions["head_yaw_joint"],
        joint_positions["head_pitch_joint"],
    )


def inverse_transform(transform: np.ndarray) -> np.ndarray:
    """Return the rigid inverse after validating a homogeneous transform."""

    matrix = np.asarray(transform, dtype=float)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise CameraTransformError("transform must be a finite 4x4 matrix")
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9):
        raise CameraTransformError("transform rotation is not orthonormal")
    inverse = np.eye(4, dtype=float)
    inverse[:3, :3] = rotation.T
    inverse[:3, 3] = -rotation.T @ matrix[:3, 3]
    return inverse
