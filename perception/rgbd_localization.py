"""Pure RGB-D localization helpers for task-target detections."""

from dataclasses import dataclass
from enum import Enum
from typing import Iterable, Mapping, Optional, Sequence

import numpy as np


class RejectReason(str, Enum):
    NONE = "NONE"
    NO_TASK_TARGET = "NO_TASK_TARGET"
    NO_VALID_DEPTH = "NO_VALID_DEPTH"
    LOW_VALID_DEPTH_RATIO = "LOW_VALID_DEPTH_RATIO"
    DEPTH_OUT_OF_RANGE = "DEPTH_OUT_OF_RANGE"
    INVALID_CAMERA_INFO = "INVALID_CAMERA_INFO"
    RGB_DEPTH_TIMESTAMP_MISMATCH = "RGB_DEPTH_TIMESTAMP_MISMATCH"
    JOINT_TIMESTAMP_MISMATCH = "JOINT_TIMESTAMP_MISMATCH"
    FK_INVALID = "FK_INVALID"
    INVALID_3D_POINT = "INVALID_3D_POINT"
    TF_UNAVAILABLE = "TF_UNAVAILABLE"
    # Backward-compatible enum aliases for previously recorded diagnostics.
    INVALID_DEPTH = "NO_VALID_DEPTH"
    INSUFFICIENT_DEPTH_PIXELS = "LOW_VALID_DEPTH_RATIO"
    TF_TIMEOUT = "JOINT_TIMESTAMP_MISMATCH"
    TRANSFORM_FAILED = "INVALID_3D_POINT"


@dataclass(frozen=True)
class LocalizationCandidate:
    class_id: int
    class_name: str
    confidence: float
    bbox_xyxy: tuple[float, float, float, float]
    center_u: float
    center_v: float
    depth_m: Optional[float]
    valid_depth_pixel_count: int
    depth_valid_ratio: float
    camera_xyz: Optional[tuple[float, float, float]]
    base_xyz: Optional[tuple[float, float, float]]
    valid: bool
    reject_reason: RejectReason


@dataclass(frozen=True)
class FrameLocalizationResult:
    task_kind: Optional[str]
    raw_detection_count: int
    task_detection_count: int
    candidates: tuple[LocalizationCandidate, ...]
    reject_reason: RejectReason

    @property
    def target_valid(self) -> bool:
        return any(candidate.valid for candidate in self.candidates)


@dataclass(frozen=True)
class DepthConfig:
    roi_fraction: float = 0.4
    min_depth_m: float = 0.1
    max_depth_m: float = 7.0
    min_valid_pixels: int = 9
    min_valid_ratio: float = 0.1
    mad_scale: float = 3.5

    def __post_init__(self):
        if not 0.0 < self.roi_fraction <= 1.0:
            raise ValueError("roi_fraction must be in (0, 1]")
        if not 0.0 <= self.min_depth_m < self.max_depth_m:
            raise ValueError("depth range is invalid")
        if self.min_valid_pixels < 1:
            raise ValueError("min_valid_pixels must be positive")
        if not 0.0 <= self.min_valid_ratio <= 1.0:
            raise ValueError("min_valid_ratio must be in [0, 1]")
        if self.mad_scale < 0.0:
            raise ValueError("mad_scale must be non-negative")


@dataclass(frozen=True)
class DepthResult:
    valid: bool
    depth_m: Optional[float]
    valid_pixel_count: int
    roi_pixel_count: int
    valid_ratio: float
    reject_reason: RejectReason
    roi_xyxy: tuple[int, int, int, int]


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_camera_matrix(cls, matrix: Sequence[float]):
        values = np.asarray(matrix, dtype=float)
        if values.size != 9:
            raise ValueError("camera matrix must contain 9 values")
        values = values.reshape(3, 3)
        intrinsics = cls(values[0, 0], values[1, 1], values[0, 2], values[1, 2])
        intrinsics.validate()
        return intrinsics

    def validate(self):
        values = np.asarray((self.fx, self.fy, self.cx, self.cy), dtype=float)
        if not np.all(np.isfinite(values)) or self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError("camera intrinsics must be finite with positive focal lengths")


def _metric_depth(depth_image: np.ndarray, encoding: str) -> np.ndarray:
    depth = np.asarray(depth_image)
    normalized_encoding = str(encoding).upper()
    if normalized_encoding in {"16UC1", "MONO16"}:
        return depth.astype(np.float64) * 1e-3
    if normalized_encoding == "32FC1":
        return depth.astype(np.float64)
    raise ValueError(f"unsupported depth encoding: {encoding!r}")


def _central_roi(
    bbox_xyxy: Sequence[float], image_shape: Sequence[int], fraction: float
) -> tuple[int, int, int, int]:
    if len(bbox_xyxy) != 4 or len(image_shape) < 2:
        raise ValueError("bbox and image shape are invalid")
    x1, y1, x2, y2 = map(float, bbox_xyxy)
    if not np.all(np.isfinite((x1, y1, x2, y2))) or x2 <= x1 or y2 <= y1:
        raise ValueError("bbox must be finite and have positive area")
    height, width = int(image_shape[0]), int(image_shape[1])
    center_x, center_y = (x1 + x2) / 2.0, (y1 + y2) / 2.0
    roi_width = max(1.0, (x2 - x1) * fraction)
    roi_height = max(1.0, (y2 - y1) * fraction)
    rx1 = max(0, min(width, int(np.floor(center_x - roi_width / 2.0))))
    ry1 = max(0, min(height, int(np.floor(center_y - roi_height / 2.0))))
    rx2 = max(0, min(width, int(np.ceil(center_x + roi_width / 2.0))))
    ry2 = max(0, min(height, int(np.ceil(center_y + roi_height / 2.0))))
    if rx2 <= rx1 or ry2 <= ry1:
        raise ValueError("bbox does not overlap the depth image")
    return rx1, ry1, rx2, ry2


def robust_depth_from_bbox(
    depth_image: np.ndarray,
    encoding: str,
    bbox_xyxy: Sequence[float],
    config: DepthConfig = DepthConfig(),
) -> DepthResult:
    """Return robust metric depth from a bbox-centred ROI."""

    empty_roi = (0, 0, 0, 0)
    try:
        depth_m = _metric_depth(depth_image, encoding)
        if depth_m.ndim != 2 or depth_m.size == 0:
            raise ValueError("depth image must be a non-empty 2D array")
        roi_xyxy = _central_roi(bbox_xyxy, depth_m.shape, config.roi_fraction)
    except (TypeError, ValueError):
        return DepthResult(False, None, 0, 0, 0.0, RejectReason.NO_VALID_DEPTH, empty_roi)

    x1, y1, x2, y2 = roi_xyxy
    roi = depth_m[y1:y2, x1:x2]
    roi_count = int(roi.size)
    finite_positive = roi[np.isfinite(roi) & (roi > 0.0)]
    if finite_positive.size == 0:
        return DepthResult(
            False, None, 0, roi_count, 0.0, RejectReason.NO_VALID_DEPTH, roi_xyxy
        )

    in_range = finite_positive[
        (finite_positive >= config.min_depth_m)
        & (finite_positive <= config.max_depth_m)
    ]
    if in_range.size == 0:
        return DepthResult(
            False,
            None,
            0,
            roi_count,
            0.0,
            RejectReason.DEPTH_OUT_OF_RANGE,
            roi_xyxy,
        )

    filtered = in_range
    if config.mad_scale > 0.0 and in_range.size >= 3:
        median = float(np.median(in_range))
        mad = float(np.median(np.abs(in_range - median)))
        if mad > 0.0:
            filtered = in_range[np.abs(in_range - median) <= config.mad_scale * mad]

    valid_count = int(filtered.size)
    valid_ratio = valid_count / roi_count if roi_count else 0.0
    if valid_count < config.min_valid_pixels or valid_ratio < config.min_valid_ratio:
        return DepthResult(
            False,
            None,
            valid_count,
            roi_count,
            valid_ratio,
            RejectReason.LOW_VALID_DEPTH_RATIO,
            roi_xyxy,
        )
    return DepthResult(
        True,
        float(np.median(filtered)),
        valid_count,
        roi_count,
        valid_ratio,
        RejectReason.NONE,
        roi_xyxy,
    )


def project_pixel_to_camera(
    u: float, v: float, depth_m: float, intrinsics: CameraIntrinsics
) -> np.ndarray:
    """Project an optical-frame pixel and metric depth into camera XYZ."""

    intrinsics.validate()
    values = np.asarray((u, v, depth_m), dtype=float)
    if not np.all(np.isfinite(values)) or depth_m <= 0.0:
        raise ValueError("pixel and depth must be finite with positive depth")
    return np.asarray(
        (
            (u - intrinsics.cx) * depth_m / intrinsics.fx,
            (v - intrinsics.cy) * depth_m / intrinsics.fy,
            depth_m,
        ),
        dtype=float,
    )


def transform_point(transform: np.ndarray, point: Sequence[float]) -> np.ndarray:
    """Apply a finite homogeneous transform to a finite XYZ point."""

    matrix = np.asarray(transform, dtype=float)
    xyz = np.asarray(point, dtype=float)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise ValueError("transform must be a finite 4x4 matrix")
    if xyz.shape != (3,) or not np.all(np.isfinite(xyz)):
        raise ValueError("point must contain three finite values")
    if not np.allclose(matrix[3], (0.0, 0.0, 0.0, 1.0), atol=1e-9):
        raise ValueError("transform must be homogeneous")
    return (matrix @ np.append(xyz, 1.0))[:3]


def _bbox_from_detection(detection: Mapping) -> tuple[float, float, float, float]:
    if "xyxy" in detection:
        values = tuple(map(float, detection["xyxy"]))
    else:
        center_x, center_y = float(detection["x"]), float(detection["y"])
        width, height = float(detection["w"]), float(detection["h"])
        values = (
            center_x - width / 2.0,
            center_y - height / 2.0,
            center_x + width / 2.0,
            center_y + height / 2.0,
        )
    if len(values) != 4:
        raise ValueError("detection bbox must contain four values")
    return values


def localize_task_candidates(
    raw_detections: Iterable[Mapping],
    task_kind: Optional[str],
    depth_image: np.ndarray,
    depth_encoding: str,
    intrinsics: Optional[CameraIntrinsics],
    transform_base_camera: Optional[np.ndarray],
    config: DepthConfig = DepthConfig(),
    unavailable_reason: Optional[RejectReason] = None,
) -> FrameLocalizationResult:
    """Localize every matching detection without retaining prior-frame state."""

    raw = tuple(raw_detections)
    matching = tuple(
        detection
        for detection in raw
        if isinstance(task_kind, str)
        and task_kind
        and detection.get("class_name", detection.get("class")) == task_kind
    )
    if not matching:
        return FrameLocalizationResult(
            task_kind, len(raw), 0, (), RejectReason.NO_TASK_TARGET
        )

    shared_reason = unavailable_reason
    if shared_reason is None:
        try:
            if intrinsics is None:
                raise ValueError("camera info unavailable")
            intrinsics.validate()
        except (TypeError, ValueError):
            shared_reason = RejectReason.INVALID_CAMERA_INFO
    if shared_reason is None and transform_base_camera is None:
        shared_reason = RejectReason.TF_UNAVAILABLE

    candidates = []
    for detection in matching:
        bbox = _bbox_from_detection(detection)
        center_u = (bbox[0] + bbox[2]) / 2.0
        center_v = (bbox[1] + bbox[3]) / 2.0
        common = dict(
            class_id=int(detection.get("class_id", -1)),
            class_name=str(detection.get("class_name", detection.get("class", ""))),
            confidence=float(detection.get("conf", detection.get("confidence", 0.0))),
            bbox_xyxy=bbox,
            center_u=center_u,
            center_v=center_v,
        )
        if shared_reason is not None:
            candidates.append(
                LocalizationCandidate(
                    **common,
                    depth_m=None,
                    valid_depth_pixel_count=0,
                    depth_valid_ratio=0.0,
                    camera_xyz=None,
                    base_xyz=None,
                    valid=False,
                    reject_reason=shared_reason,
                )
            )
            continue

        depth = robust_depth_from_bbox(depth_image, depth_encoding, bbox, config)
        if not depth.valid:
            candidates.append(
                LocalizationCandidate(
                    **common,
                    depth_m=None,
                    valid_depth_pixel_count=depth.valid_pixel_count,
                    depth_valid_ratio=depth.valid_ratio,
                    camera_xyz=None,
                    base_xyz=None,
                    valid=False,
                    reject_reason=depth.reject_reason,
                )
            )
            continue

        try:
            camera = project_pixel_to_camera(
                center_u, center_v, depth.depth_m, intrinsics
            )
            base = transform_point(transform_base_camera, camera)
            if (
                not np.all(np.isfinite(camera))
                or not np.all(np.isfinite(base))
                or camera[2] <= 0.0
                or np.allclose(camera, 0.0)
                or np.allclose(base, 0.0)
            ):
                raise ValueError("invalid localized 3D point")
        except (TypeError, ValueError):
            candidates.append(
                LocalizationCandidate(
                    **common,
                    depth_m=depth.depth_m,
                    valid_depth_pixel_count=depth.valid_pixel_count,
                    depth_valid_ratio=depth.valid_ratio,
                    camera_xyz=None,
                    base_xyz=None,
                    valid=False,
                    reject_reason=RejectReason.INVALID_3D_POINT,
                )
            )
            continue
        candidates.append(
            LocalizationCandidate(
                **common,
                depth_m=depth.depth_m,
                valid_depth_pixel_count=depth.valid_pixel_count,
                depth_valid_ratio=depth.valid_ratio,
                camera_xyz=tuple(map(float, camera)),
                base_xyz=tuple(map(float, base)),
                valid=True,
                reject_reason=RejectReason.NONE,
            )
        )

    frame_reason = (
        RejectReason.NONE
        if any(candidate.valid for candidate in candidates)
        else candidates[0].reject_reason
    )
    return FrameLocalizationResult(
        task_kind, len(raw), len(matching), tuple(candidates), frame_reason
    )
