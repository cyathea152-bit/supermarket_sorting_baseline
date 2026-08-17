"""Close-range RGB-D relock guided by, but independent from, an odom anchor."""

from dataclasses import dataclass
from typing import Optional

import numpy as np

from common.target_snapshot import transform_point, validate_transform
from perception.camera_transform_provider import inverse_transform
from perception.rgbd_localization import CameraIntrinsics


@dataclass(frozen=True)
class AnchoredRelockConfig:
    depth_tolerance_m: float = 0.14
    world_residual_limit_m: float = 0.10
    minimum_depth_pixels: int = 20
    minimum_depth_ratio: float = 0.025
    bbox_scale_margin: float = 1.20
    minimum_roi_width_px: float = 24.0
    minimum_roi_height_px: float = 48.0
    required_samples: int = 5
    max_sample_jump_m: float = 0.08
    max_position_std_m: float = 0.035

    def __post_init__(self):
        values = np.asarray(tuple(self.__dict__.values()), dtype=float)
        if not np.all(np.isfinite(values)) or np.any(values <= 0.0):
            raise ValueError("anchored relock limits must be finite and positive")
        if self.minimum_depth_ratio > 1.0:
            raise ValueError("minimum depth ratio cannot exceed one")
        if int(self.minimum_depth_pixels) != self.minimum_depth_pixels:
            raise ValueError("minimum depth pixels must be an integer")
        if int(self.required_samples) != self.required_samples:
            raise ValueError("required samples must be an integer")


@dataclass(frozen=True)
class AnchoredFrameResult:
    valid: bool
    reason: str
    predicted_pixel_uv: Optional[tuple[float, float]] = None
    roi_xyxy: Optional[tuple[int, int, int, int]] = None
    camera_xyz_m: Optional[tuple[float, float, float]] = None
    base_xyz_m: Optional[tuple[float, float, float]] = None
    odom_xyz_m: Optional[tuple[float, float, float]] = None
    world_residual_m: Optional[float] = None
    valid_depth_pixels: int = 0
    valid_depth_ratio: float = 0.0


@dataclass(frozen=True)
class AnchoredLockResult:
    camera_xyz_m: tuple[float, float, float]
    base_xyz_m: tuple[float, float, float]
    odom_xyz_m: tuple[float, float, float]
    sample_count: int
    position_std_m: tuple[float, float, float]
    max_jump_m: float
    maximum_world_residual_m: float


def _depth_metres(depth_image, encoding):
    depth = np.asarray(depth_image)
    normalized = str(encoding).upper()
    if normalized in {"16UC1", "MONO16"}:
        return depth.astype(np.float64) * 1e-3
    if normalized == "32FC1":
        return depth.astype(np.float64)
    raise ValueError("unsupported depth encoding")


def anchored_depth_observation(
    *,
    odom_anchor_xyz_m,
    t_odom_base,
    t_base_camera,
    intrinsics: CameraIntrinsics,
    depth_image,
    depth_encoding: str,
    prior_bbox_xyxy,
    prior_camera_depth_m: float,
    config: AnchoredRelockConfig = AnchoredRelockConfig(),
) -> AnchoredFrameResult:
    """Measure a fresh point near the projected odom anchor in aligned depth."""

    try:
        anchor = np.asarray(odom_anchor_xyz_m, dtype=float)
        bbox = np.asarray(prior_bbox_xyxy, dtype=float)
        if anchor.shape != (3,) or bbox.shape != (4,):
            raise ValueError("anchor or bbox shape is invalid")
        if not np.all(np.isfinite(np.r_[anchor, bbox, prior_camera_depth_m])):
            raise ValueError("anchor inputs must be finite")
        if bbox[2] <= bbox[0] or bbox[3] <= bbox[1] or prior_camera_depth_m <= 0.0:
            raise ValueError("prior bbox and camera depth must be positive")
        t_ob = validate_transform(t_odom_base, "T_odom_base")
        t_bc = validate_transform(t_base_camera, "T_base_camera")
        intrinsics.validate()
        depth = _depth_metres(depth_image, depth_encoding)
        if depth.ndim != 2 or depth.size == 0:
            raise ValueError("depth must be a non-empty 2D image")
    except (TypeError, ValueError):
        return AnchoredFrameResult(False, "INVALID_INPUT")

    expected_base = np.asarray(transform_point(np.linalg.inv(t_ob), anchor))
    expected_camera = np.asarray(
        transform_point(inverse_transform(t_bc), expected_base)
    )
    if expected_camera[2] <= 0.0:
        return AnchoredFrameResult(False, "ANCHOR_BEHIND_CAMERA")
    u = intrinsics.fx * expected_camera[0] / expected_camera[2] + intrinsics.cx
    v = intrinsics.fy * expected_camera[1] / expected_camera[2] + intrinsics.cy
    if not np.all(np.isfinite((u, v))):
        return AnchoredFrameResult(False, "INVALID_PROJECTION")

    scale = float(np.clip(prior_camera_depth_m / expected_camera[2], 0.5, 5.0))
    width = max(config.minimum_roi_width_px, (bbox[2] - bbox[0]) * scale)
    height = max(config.minimum_roi_height_px, (bbox[3] - bbox[1]) * scale)
    width *= config.bbox_scale_margin
    height *= config.bbox_scale_margin
    rows, columns = depth.shape
    x1 = max(0, min(columns, int(np.floor(u - width / 2.0))))
    x2 = max(0, min(columns, int(np.ceil(u + width / 2.0))))
    y1 = max(0, min(rows, int(np.floor(v - height / 2.0))))
    y2 = max(0, min(rows, int(np.ceil(v + height / 2.0))))
    roi_xyxy = (x1, y1, x2, y2)
    if x2 <= x1 or y2 <= y1:
        return AnchoredFrameResult(
            False, "ANCHOR_OUTSIDE_IMAGE", (float(u), float(v)), roi_xyxy
        )

    roi = depth[y1:y2, x1:x2]
    valid = (
        np.isfinite(roi)
        & (roi > 0.0)
        & (np.abs(roi - expected_camera[2]) <= config.depth_tolerance_m)
    )
    count = int(np.count_nonzero(valid))
    ratio = count / int(roi.size)
    if count < config.minimum_depth_pixels or ratio < config.minimum_depth_ratio:
        return AnchoredFrameResult(
            False,
            "INSUFFICIENT_ANCHOR_DEPTH",
            (float(u), float(v)),
            roi_xyxy,
            valid_depth_pixels=count,
            valid_depth_ratio=float(ratio),
        )

    local_v, local_u = np.nonzero(valid)
    depths = roi[valid]
    camera_points = np.column_stack(
        (
            (local_u + x1 - intrinsics.cx) * depths / intrinsics.fx,
            (local_v + y1 - intrinsics.cy) * depths / intrinsics.fy,
            depths,
        )
    )
    camera_point = np.median(camera_points, axis=0)
    base_point = np.asarray(transform_point(t_bc, camera_point))
    odom_point = np.asarray(transform_point(t_ob, base_point))
    residual = float(np.linalg.norm(odom_point - anchor))
    if residual > config.world_residual_limit_m:
        return AnchoredFrameResult(
            False,
            "ODOM_REASSOCIATION_RESIDUAL",
            (float(u), float(v)),
            roi_xyxy,
            tuple(map(float, camera_point)),
            tuple(map(float, base_point)),
            tuple(map(float, odom_point)),
            residual,
            count,
            float(ratio),
        )
    return AnchoredFrameResult(
        True,
        "PASS",
        (float(u), float(v)),
        roi_xyxy,
        tuple(map(float, camera_point)),
        tuple(map(float, base_point)),
        tuple(map(float, odom_point)),
        residual,
        count,
        float(ratio),
    )


class MultiFrameAnchoredRelock:
    def __init__(self, config: AnchoredRelockConfig = AnchoredRelockConfig()):
        self.config = config
        self.samples = []
        self.stamps = set()
        self.result = None

    def observe(self, stamp: float, observation: AnchoredFrameResult) -> bool:
        if (
            self.result is not None
            or not observation.valid
            or not np.isfinite(stamp)
            or stamp in self.stamps
        ):
            return False
        point = np.asarray(observation.odom_xyz_m, dtype=float)
        if self.samples:
            jump = float(np.linalg.norm(point - self.samples[-1][1]))
            if jump > self.config.max_sample_jump_m:
                return False
        self.samples.append((float(stamp), point, observation))
        self.stamps.add(float(stamp))
        if len(self.samples) < self.config.required_samples:
            return True

        points = np.asarray([sample[1] for sample in self.samples[-self.config.required_samples :]])
        std = np.std(points, axis=0)
        if np.any(std > self.config.max_position_std_m):
            return False
        jumps = np.linalg.norm(np.diff(points, axis=0), axis=1)
        selected = self.samples[-self.config.required_samples :]
        self.result = AnchoredLockResult(
            camera_xyz_m=tuple(map(float, np.median([item[2].camera_xyz_m for item in selected], axis=0))),
            base_xyz_m=tuple(map(float, np.median([item[2].base_xyz_m for item in selected], axis=0))),
            odom_xyz_m=tuple(map(float, np.median(points, axis=0))),
            sample_count=self.config.required_samples,
            position_std_m=tuple(map(float, std)),
            max_jump_m=float(np.max(jumps)) if jumps.size else 0.0,
            maximum_world_residual_m=max(float(item[2].world_residual_m) for item in selected),
        )
        return True
