"""Typed grasp profiles with explicit validation maturity."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any, Mapping

import yaml


class ValidationStatus(str, Enum):
    UNTESTED = "UNTESTED"
    EXPERIMENTAL = "EXPERIMENTAL"
    VALIDATED = "VALIDATED"
    PRODUCTION_READY = "PRODUCTION_READY"


@dataclass(frozen=True)
class GraspProfile:
    kind: str
    enabled: bool
    validation_status: ValidationStatus
    grasp_family: str
    preferred_arm: str
    pregrasp_distance: float
    approach_distance: float
    grasp_height_offset: float
    tool_roll: float
    tool_pitch: float
    tool_yaw: float
    gripper_open_position: float
    gripper_close_position: float
    lift_distance: float
    retreat_distance: float
    allowed_layers: tuple[int, ...]
    allowed_columns: tuple[int, ...]
    max_attempts: int
    minimum_detection_confidence: float
    minimum_pose_samples: int
    success_verification: str

    def __post_init__(self) -> None:
        if not isinstance(self.kind, str) or not self.kind.strip():
            raise ValueError("profile kind must be non-empty")
        if self.preferred_arm not in ("l", "r"):
            raise ValueError("preferred_arm must be l or r")
        if not isinstance(self.validation_status, ValidationStatus):
            object.__setattr__(self, "validation_status", ValidationStatus(self.validation_status))
        for name in ("pregrasp_distance", "approach_distance", "lift_distance", "retreat_distance", "minimum_detection_confidence"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
        for name in ("tool_roll", "tool_pitch", "tool_yaw", "grasp_height_offset"):
            if not math.isfinite(float(getattr(self, name))):
                raise ValueError(f"{name} must be finite")
        if not 0.0 <= self.gripper_close_position <= 1.0 or not 0.0 <= self.gripper_open_position <= 1.0:
            raise ValueError("gripper positions must be in [0, 1]")
        if not 0.0 <= self.minimum_detection_confidence <= 1.0:
            raise ValueError("minimum_detection_confidence must be in [0, 1]")
        if type(self.max_attempts) is not int or self.max_attempts < 1:
            raise ValueError("max_attempts must be positive")
        if type(self.minimum_pose_samples) is not int or self.minimum_pose_samples < 1:
            raise ValueError("minimum_pose_samples must be positive")
        if not self.allowed_layers or not all(layer in (1, 2, 3) for layer in self.allowed_layers):
            raise ValueError("allowed_layers must contain only 1..3")
        if not self.allowed_columns or not all(column in (1, 2, 3) for column in self.allowed_columns):
            raise ValueError("allowed_columns must contain only 1..3")

    @property
    def production_ready(self) -> bool:
        return self.enabled and self.validation_status in (ValidationStatus.VALIDATED, ValidationStatus.PRODUCTION_READY)


class GraspProfileDatabase:
    def __init__(self, profiles: Mapping[str, GraspProfile]) -> None:
        self._profiles = dict(profiles)
        if len(self._profiles) != 9:
            raise ValueError("M4 grasp profile database must contain all nine products")

    @classmethod
    def load(cls, path: str | Path | None = None) -> "GraspProfileDatabase":
        config_path = Path(path) if path is not None else Path(__file__).resolve().parents[1] / "config" / "grasp_profiles.yaml"
        try:
            payload = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as exc:
            raise ValueError(f"failed to load grasp profiles: {exc}") from exc
        if not isinstance(payload, dict) or not isinstance(payload.get("profiles"), dict):
            raise ValueError("grasp_profiles.yaml must contain profiles mapping")
        profiles = {}
        for kind, raw in payload["profiles"].items():
            if not isinstance(kind, str) or not isinstance(raw, dict):
                raise ValueError("each grasp profile must be a mapping")
            values = dict(raw)
            values["kind"] = kind
            values["validation_status"] = ValidationStatus(values["validation_status"])
            values["allowed_layers"] = tuple(int(value) for value in values["allowed_layers"])
            values["allowed_columns"] = tuple(int(value) for value in values["allowed_columns"])
            profiles[kind] = GraspProfile(**values)
        return cls(profiles)

    def get(self, kind: str) -> GraspProfile:
        try:
            return self._profiles[kind]
        except KeyError as exc:
            raise KeyError(kind) from exc

    @property
    def profiles(self) -> tuple[GraspProfile, ...]:
        return tuple(self._profiles.values())
