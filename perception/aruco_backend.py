"""OpenCV ArUco shelf-marker detection from participant-visible RGB frames."""

from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np
from scipy.spatial.transform import Rotation

from core.perception import ArucoDetector, MarkerObservation, ObjectPose


ARUCO_DICTIONARY_NAME = "DICT_4X4_50"
DEFAULT_MARKER_LENGTH_M = 0.03
SUPPORTED_MARKER_IDS = frozenset(range(45))


@dataclass(frozen=True)
class CameraCalibration:
    matrix: np.ndarray
    distortion: np.ndarray
    frame_id: str

    def __post_init__(self) -> None:
        matrix = np.asarray(self.matrix, dtype=np.float64)
        distortion = np.asarray(self.distortion, dtype=np.float64).reshape(-1)
        if distortion.size == 0:
            distortion = np.zeros(5, dtype=np.float64)
        if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
            raise ValueError("camera matrix must be finite 3x3")
        if matrix[0, 0] <= 0.0 or matrix[1, 1] <= 0.0:
            raise ValueError("camera focal lengths must be positive")
        if distortion.size < 4 or not np.all(np.isfinite(distortion)):
            raise ValueError("camera distortion must contain finite coefficients")
        if not isinstance(self.frame_id, str) or not self.frame_id.strip():
            raise ValueError("camera frame_id must be non-empty")
        object.__setattr__(self, "matrix", matrix.copy())
        object.__setattr__(self, "distortion", distortion.copy())


@dataclass(frozen=True)
class TimedFrameTransform:
    matrix: np.ndarray
    source_frame: str
    target_frame: str
    timestamp: float

    def __post_init__(self) -> None:
        matrix = np.asarray(self.matrix, dtype=np.float64)
        if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
            raise ValueError("frame transform must be finite 4x4")
        if not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-8):
            raise ValueError("frame transform must be homogeneous")
        if not self.source_frame.strip() or not self.target_frame.strip():
            raise ValueError("transform frames must be non-empty")
        if not math.isfinite(self.timestamp) or self.timestamp < 0.0:
            raise ValueError("transform timestamp must be finite and non-negative")
        object.__setattr__(self, "matrix", matrix.copy())


class OpenCVArucoDetector(ArucoDetector):
    """Estimate IDs 0..44 with OpenCV and optional fresh camera-to-world TF."""

    def __init__(
        self,
        *,
        marker_length_m: float = DEFAULT_MARKER_LENGTH_M,
        maximum_transform_age_sec: float = 0.20,
        minimum_marker_side_pixels: float = 12.0,
        maximum_side_ratio: float = 2.0,
    ) -> None:
        if not math.isfinite(marker_length_m) or marker_length_m <= 0.0:
            raise ValueError("marker length must be finite and positive")
        if not math.isfinite(maximum_transform_age_sec) or maximum_transform_age_sec <= 0.0:
            raise ValueError("maximum transform age must be finite and positive")
        if not math.isfinite(minimum_marker_side_pixels) or minimum_marker_side_pixels <= 0.0:
            raise ValueError("minimum marker side must be finite and positive")
        if not math.isfinite(maximum_side_ratio) or maximum_side_ratio < 1.0:
            raise ValueError("maximum marker side ratio must be finite and >= 1")
        import cv2

        self.cv2 = cv2
        self.dictionary_id = cv2.aruco.DICT_4X4_50
        self.dictionary = cv2.aruco.getPredefinedDictionary(self.dictionary_id)
        self.parameters = cv2.aruco.DetectorParameters()
        self.marker_length_m = float(marker_length_m)
        self.maximum_transform_age_sec = float(maximum_transform_age_sec)
        self.minimum_marker_side_pixels = float(minimum_marker_side_pixels)
        self.maximum_side_ratio = float(maximum_side_ratio)
        self.camera: CameraCalibration | None = None
        self.transform: TimedFrameTransform | None = None
        self.last_pixel_evidence: dict[int, dict[str, object]] = {}
        self.last_camera_poses: dict[int, tuple[float, float, float]] = {}
        self.last_camera_quaternions: dict[int, tuple[float, float, float, float]] = {}
        self.last_world_quaternions: dict[int, tuple[float, float, float, float]] = {}

    def set_camera_info(self, matrix: np.ndarray, distortion: np.ndarray, *, frame_id: str) -> None:
        self.camera = CameraCalibration(matrix, distortion, frame_id)

    def set_frame_transform(self, transform: TimedFrameTransform | None) -> None:
        self.transform = transform

    def detect(self, image: object, *, timestamp: float, frame_id: str) -> tuple[MarkerObservation, ...]:
        if self.camera is None:
            raise RuntimeError("CAMERA_INFO_REQUIRED")
        if not math.isfinite(timestamp) or timestamp < 0.0:
            raise ValueError("timestamp must be finite and non-negative")
        if frame_id != self.camera.frame_id:
            raise ValueError("IMAGE_CAMERA_FRAME_MISMATCH")
        frame = np.asarray(image)
        if frame.ndim not in (2, 3) or frame.size == 0:
            raise ValueError("image must be a non-empty grayscale or color frame")

        detector = self.cv2.aruco.ArucoDetector(self.dictionary, self.parameters)
        corners, ids, _ = detector.detectMarkers(frame)
        self.last_pixel_evidence = {}
        self.last_camera_poses = {}
        self.last_camera_quaternions = {}
        self.last_world_quaternions = {}
        if ids is None or not corners:
            return ()
        rvecs, tvecs, _ = self.cv2.aruco.estimatePoseSingleMarkers(
            corners, self.marker_length_m, self.camera.matrix, self.camera.distortion
        )
        observations = []
        for index, marker_id_raw in enumerate(ids.reshape(-1)):
            marker_id = int(marker_id_raw)
            if marker_id not in SUPPORTED_MARKER_IDS:
                continue
            image_corners = np.asarray(corners[index], dtype=np.float64).reshape(4, 2)
            side_lengths = np.linalg.norm(
                image_corners - np.roll(image_corners, -1, axis=0), axis=1
            )
            if not self._pixel_geometry_is_resolved(side_lengths):
                continue
            camera_xyz = np.asarray(tvecs[index], dtype=np.float64).reshape(3)
            if not np.all(np.isfinite(camera_xyz)) or camera_xyz[2] <= 0.0:
                continue
            output_xyz, output_frame = self._transform_point(camera_xyz, timestamp)
            camera_rotation = Rotation.from_rotvec(
                np.asarray(rvecs[index], dtype=np.float64).reshape(3)
            )
            world_rotation = camera_rotation
            if self.transform is not None:
                world_rotation = Rotation.from_matrix(
                    self.transform.matrix[:3, :3] @ camera_rotation.as_matrix()
                )
            perimeter = float(self.cv2.arcLength(image_corners.astype(np.float32), True))
            self.last_pixel_evidence[marker_id] = {
                "corners": image_corners.tolist(),
                "perimeter_pixels": perimeter,
                "minimum_side_pixels": float(np.min(side_lengths)),
            }
            self.last_camera_poses[marker_id] = tuple(map(float, camera_xyz))
            self.last_camera_quaternions[marker_id] = tuple(
                map(float, camera_rotation.as_quat())
            )
            self.last_world_quaternions[marker_id] = tuple(
                map(float, world_rotation.as_quat())
            )
            scale = max(frame.shape[0], frame.shape[1], 1)
            confidence = float(np.clip(perimeter / (0.20 * scale), 0.0, 1.0))
            pose = ObjectPose(*map(float, output_xyz), output_frame, timestamp, confidence)
            observations.append(MarkerObservation(marker_id, pose, timestamp))
        return tuple(sorted(observations, key=lambda item: item.marker_id))

    def _pixel_geometry_is_resolved(self, side_lengths: np.ndarray) -> bool:
        side_lengths = np.asarray(side_lengths, dtype=np.float64).reshape(-1)
        if side_lengths.size != 4 or not np.all(np.isfinite(side_lengths)):
            return False
        shortest = float(np.min(side_lengths))
        longest = float(np.max(side_lengths))
        return (
            shortest >= self.minimum_marker_side_pixels
            and longest / shortest <= self.maximum_side_ratio
        )

    def _transform_point(self, camera_xyz: np.ndarray, timestamp: float) -> tuple[np.ndarray, str]:
        if self.transform is None:
            return camera_xyz, self.camera.frame_id
        transform = self.transform
        if transform.source_frame != self.camera.frame_id:
            raise RuntimeError("CAMERA_TF_FRAME_MISMATCH")
        if abs(timestamp - transform.timestamp) > self.maximum_transform_age_sec:
            raise RuntimeError("CAMERA_TF_STALE")
        point = transform.matrix @ np.array([*camera_xyz, 1.0], dtype=np.float64)
        if not np.all(np.isfinite(point[:3])):
            raise RuntimeError("CAMERA_TF_INVALID")
        return point[:3], transform.target_frame


@dataclass(frozen=True)
class MarkerTrack:
    marker_id: int
    observation_count: int
    pose: ObjectPose | None
    last_seen: float
    pose_variance: tuple[float, float, float]
    stable: bool
    confidence: float


class MarkerTracker:
    """Windowed robust marker confirmation; a single observation never confirms."""

    def __init__(self, *, window_size: int = 5, minimum_observations: int = 3, maximum_age_sec: float = 0.50, maximum_axis_variance: float = 0.0004, outlier_mad_scale: float = 3.5) -> None:
        if type(window_size) is not int or window_size < 3:
            raise ValueError("window_size must be an integer >= 3")
        if type(minimum_observations) is not int or not 2 <= minimum_observations <= window_size:
            raise ValueError("minimum_observations must be within the window")
        if maximum_age_sec <= 0.0 or maximum_axis_variance <= 0.0 or outlier_mad_scale <= 0.0:
            raise ValueError("tracker thresholds must be positive")
        self.window_size = window_size
        self.minimum_observations = minimum_observations
        self.maximum_age_sec = float(maximum_age_sec)
        self.maximum_axis_variance = float(maximum_axis_variance)
        self.outlier_mad_scale = float(outlier_mad_scale)
        self._history: dict[int, deque[MarkerObservation]] = defaultdict(lambda: deque(maxlen=self.window_size))

    def update(self, observations: Iterable[MarkerObservation], *, now: float) -> tuple[MarkerTrack, ...]:
        if not math.isfinite(now) or now < 0.0:
            raise ValueError("now must be finite and non-negative")
        for observation in observations:
            if not isinstance(observation, MarkerObservation):
                raise TypeError("tracker accepts MarkerObservation only")
            self._history[observation.marker_id].append(observation)
        return tuple(self.track(marker_id, now=now) for marker_id in sorted(self._history))

    def track(self, marker_id: int, *, now: float) -> MarkerTrack:
        history = list(self._history.get(marker_id, ()))
        recent = [item for item in history if 0.0 <= now - item.timestamp <= self.maximum_age_sec]
        if not recent:
            return MarkerTrack(marker_id, 0, None, 0.0, (math.inf,) * 3, False, 0.0)
        frame_ids = {item.pose.frame_id for item in recent}
        if len(frame_ids) != 1:
            return MarkerTrack(marker_id, len(recent), None, recent[-1].timestamp, (math.inf,) * 3, False, 0.0)
        xyz = np.asarray([[item.pose.x, item.pose.y, item.pose.z] for item in recent])
        median = np.median(xyz, axis=0)
        deviations = np.abs(xyz - median)
        mad = np.median(deviations, axis=0)
        limits = self.outlier_mad_scale * np.maximum(mad, 1e-4)
        keep = np.all(deviations <= limits, axis=1)
        filtered = xyz[keep]
        filtered_items = [item for item, accepted in zip(recent, keep) if accepted]
        if not len(filtered):
            return MarkerTrack(marker_id, 0, None, recent[-1].timestamp, (math.inf,) * 3, False, 0.0)
        center = np.median(filtered, axis=0)
        variance = np.var(filtered, axis=0)
        confidence = float(np.median([item.pose.confidence for item in filtered_items]))
        stable = len(filtered) >= self.minimum_observations and bool(np.all(variance <= self.maximum_axis_variance))
        pose = ObjectPose(*map(float, center), next(iter(frame_ids)), float(max(item.timestamp for item in filtered_items)), confidence)
        return MarkerTrack(marker_id, len(filtered), pose, pose.timestamp, tuple(map(float, variance)), stable, confidence)
