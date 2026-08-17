"""Pure state and statistics for R1 random target search and 3D locking."""

from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Iterable, Optional

import numpy as np


class SearchState(str, Enum):
    WAIT_TASK = "WAIT_TASK"
    SEARCH_TARGET = "SEARCH_TARGET"
    TARGET_CANDIDATE = "TARGET_CANDIDATE"
    TARGET_3D_VALIDATE = "TARGET_3D_VALIDATE"
    TARGET_LOCKED = "TARGET_LOCKED"


@dataclass(frozen=True)
class LockConfig:
    required_samples: int = 5
    history_size: int = 10
    max_position_std_m: tuple[float, float, float] = (0.06, 0.06, 0.08)
    max_jump_m: float = 0.15
    max_sensor_skew_s: float = 0.20

    def __post_init__(self):
        if self.required_samples < 2:
            raise ValueError("required_samples must be at least two")
        if self.history_size < self.required_samples:
            raise ValueError("history_size must cover required_samples")
        std = np.asarray(self.max_position_std_m, dtype=float)
        if std.shape != (3,) or not np.all(np.isfinite(std)) or np.any(std <= 0.0):
            raise ValueError("max_position_std_m must contain three positive values")
        if not np.isfinite(self.max_jump_m) or self.max_jump_m <= 0.0:
            raise ValueError("max_jump_m must be positive")
        if not np.isfinite(self.max_sensor_skew_s) or self.max_sensor_skew_s < 0.0:
            raise ValueError("max_sensor_skew_s must be non-negative")


@dataclass(frozen=True)
class TargetObservation:
    kind: str
    confidence: float
    bbox_xyxy: tuple[float, float, float, float]
    rgb_stamp: float
    depth_stamp: float
    joint_stamp: float
    camera_xyz: tuple[float, float, float]
    base_xyz: tuple[float, float, float]
    depth_valid_ratio: float

    def valid_for(self, target_kind: str, max_sensor_skew_s: float) -> bool:
        if self.kind != target_kind:
            return False
        numeric = np.asarray(
            (
                self.confidence,
                *self.bbox_xyxy,
                self.rgb_stamp,
                self.depth_stamp,
                self.joint_stamp,
                *self.camera_xyz,
                *self.base_xyz,
                self.depth_valid_ratio,
            ),
            dtype=float,
        )
        if not np.all(np.isfinite(numeric)):
            return False
        if self.confidence < 0.0 or not 0.0 < self.depth_valid_ratio <= 1.0:
            return False
        camera = np.asarray(self.camera_xyz, dtype=float)
        base = np.asarray(self.base_xyz, dtype=float)
        if camera[2] <= 0.0 or np.allclose(camera, 0.0) or np.allclose(base, 0.0):
            return False
        stamp_skew = max(
            abs(self.rgb_stamp - self.depth_stamp),
            abs(self.rgb_stamp - self.joint_stamp),
        )
        return stamp_skew <= max_sensor_skew_s


@dataclass(frozen=True)
class TargetLockResult:
    kind: str
    confidence: float
    bbox_xyxy: tuple[float, float, float, float]
    rgb_stamp: float
    depth_stamp: float
    joint_stamp: float
    sample_count: int
    camera_xyz_m: tuple[float, float, float]
    base_xyz_m: tuple[float, float, float]
    position_std_m: tuple[float, float, float]
    max_jump_m: float
    depth_valid_ratio: float


class MultiFrameTargetLock:
    """Associate one task-class target and lock only stable synchronized 3D samples."""

    def __init__(self, config: LockConfig = LockConfig()):
        self.config = config
        self.target_kind: Optional[str] = None
        self.state = SearchState.WAIT_TASK
        self._samples: deque[TargetObservation] = deque(maxlen=config.history_size)
        self.result: Optional[TargetLockResult] = None

    @property
    def samples(self) -> tuple[TargetObservation, ...]:
        return tuple(self._samples)

    def set_target(self, target_kind: Optional[str]):
        self._samples.clear()
        self.result = None
        self.target_kind = target_kind if isinstance(target_kind, str) and target_kind else None
        self.state = (
            SearchState.SEARCH_TARGET if self.target_kind else SearchState.WAIT_TASK
        )

    def resume_search(self):
        if self.state == SearchState.TARGET_LOCKED:
            return
        self._samples.clear()
        self.result = None
        self.state = (
            SearchState.SEARCH_TARGET if self.target_kind else SearchState.WAIT_TASK
        )

    def choose_observation(
        self, observations: Iterable[TargetObservation]
    ) -> Optional[TargetObservation]:
        """Choose only among exact task-kind candidates; never fall back by confidence."""

        if self.target_kind is None:
            return None
        valid = [
            item
            for item in observations
            if item.valid_for(self.target_kind, self.config.max_sensor_skew_s)
        ]
        if not valid:
            return None
        if not self._samples:
            return max(valid, key=lambda item: item.confidence)
        reference = np.median(
            np.asarray([item.base_xyz for item in self._samples], dtype=float), axis=0
        )
        return min(
            valid,
            key=lambda item: (
                float(np.linalg.norm(np.asarray(item.base_xyz) - reference)),
                -item.confidence,
            ),
        )

    def observe(self, observation: TargetObservation) -> bool:
        """Accept at most one synchronized sample per RGB frame and update lock state."""

        if self.state == SearchState.TARGET_LOCKED or self.target_kind is None:
            return False
        if not observation.valid_for(
            self.target_kind, self.config.max_sensor_skew_s
        ):
            return False
        if self._samples and observation.rgb_stamp <= self._samples[-1].rgb_stamp:
            return False

        if self._samples:
            reference = np.median(
                np.asarray([item.base_xyz for item in self._samples], dtype=float), axis=0
            )
            jump = float(np.linalg.norm(np.asarray(observation.base_xyz) - reference))
            if jump > self.config.max_jump_m:
                return False

        self._samples.append(observation)
        if len(self._samples) == 1:
            self.state = SearchState.TARGET_CANDIDATE
            return True
        self.state = SearchState.TARGET_3D_VALIDATE
        self._try_lock()
        return True

    def _try_lock(self):
        if len(self._samples) < self.config.required_samples:
            return
        samples = tuple(self._samples)
        base = np.asarray([item.base_xyz for item in samples], dtype=float)
        camera = np.asarray([item.camera_xyz for item in samples], dtype=float)
        position_std = np.std(base, axis=0)
        if np.any(position_std > np.asarray(self.config.max_position_std_m)):
            return
        jumps = np.linalg.norm(np.diff(base, axis=0), axis=1)
        max_jump = float(np.max(jumps)) if jumps.size else 0.0
        if max_jump > self.config.max_jump_m:
            return

        self.result = TargetLockResult(
            kind=self.target_kind,
            confidence=float(np.median([item.confidence for item in samples])),
            bbox_xyxy=tuple(
                map(
                    float,
                    np.median(
                        np.asarray([item.bbox_xyxy for item in samples], dtype=float),
                        axis=0,
                    ),
                )
            ),
            # The lock is completed by the newest unique synchronized RGB frame.
            # Keep that frame's complete source-stamp triplet for provenance.
            rgb_stamp=float(samples[-1].rgb_stamp),
            depth_stamp=float(samples[-1].depth_stamp),
            joint_stamp=float(samples[-1].joint_stamp),
            sample_count=len(samples),
            camera_xyz_m=tuple(map(float, np.median(camera, axis=0))),
            base_xyz_m=tuple(map(float, np.median(base, axis=0))),
            position_std_m=tuple(map(float, position_std)),
            max_jump_m=max_jump,
            depth_valid_ratio=float(
                np.median([item.depth_valid_ratio for item in samples])
            ),
        )
        self.state = SearchState.TARGET_LOCKED


class SearchTimeoutTracker:
    """Pure observation timeout progression used while no task target is visible."""

    def __init__(self, observation_count: int, dwell_s: float = 1.0, timeout_s: float = 4.0):
        if observation_count < 1:
            raise ValueError("observation_count must be positive")
        if dwell_s < 0.0 or timeout_s <= 0.0:
            raise ValueError("search timing is invalid")
        self.observation_count = observation_count
        self.dwell_s = float(dwell_s)
        self.timeout_s = float(timeout_s)
        self.index = 0
        self.parked_at: Optional[float] = None
        self.vision_started_at: Optional[float] = None
        self.visited_count = 0

    def reset(self):
        self.index = 0
        self.parked_at = None
        self.vision_started_at = None
        self.visited_count = 0

    def mark_parked(self, now: float):
        if self.parked_at is None:
            self.parked_at = float(now)
            self.vision_started_at = None
            self.visited_count += 1

    def note_vision_frame(self, now: float):
        if self.parked_at is not None and self.vision_started_at is None:
            self.vision_started_at = float(now)

    def ready(self, now: float) -> bool:
        return self.parked_at is not None and now - self.parked_at >= self.dwell_s

    def advance_if_timed_out(self, now: float) -> bool:
        if self.parked_at is None or self.vision_started_at is None:
            return False
        timeout_start = max(self.parked_at + self.dwell_s, self.vision_started_at)
        if now - timeout_start < self.timeout_s:
            return False
        self.index = (self.index + 1) % self.observation_count
        self.parked_at = None
        self.vision_started_at = None
        return True
