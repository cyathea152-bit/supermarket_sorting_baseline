"""Delivery platform geometry without a hard-coded world pose."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

import yaml


class DeliverySlotStatus(str, Enum):
    FREE = "FREE"
    RESERVED = "RESERVED"
    OCCUPIED = "OCCUPIED"
    UNCERTAIN = "UNCERTAIN"


@dataclass(frozen=True)
class DeliveryPose:
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    frame_id: str

    def __post_init__(self) -> None:
        if any(not math.isfinite(value) for value in (self.x, self.y, self.z, self.roll, self.pitch, self.yaw)):
            raise ValueError("delivery pose values must be finite")
        if not isinstance(self.frame_id, str) or not self.frame_id.strip():
            raise ValueError("delivery pose frame_id must be non-empty")


@dataclass(frozen=True)
class DeliveryPlatformPose:
    pose: DeliveryPose
    source: str
    timestamp: float
    confidence: float
    source_document: str | None = None
    source_section: str | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.pose, DeliveryPose):
            raise TypeError("pose must be DeliveryPose")
        if not isinstance(self.source, str) or not self.source.strip():
            raise ValueError("delivery platform pose source must be explicit")
        if self.source.upper() in {"UNKNOWN", "GUESSED", "INFERRED_FROM_TASK_ID"}:
            raise ValueError("delivery platform pose source is not auditable")
        if not math.isfinite(self.timestamp) or self.timestamp < 0.0:
            raise ValueError("timestamp must be finite and non-negative")
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be in [0, 1]")
        for value in (self.source_document, self.source_section):
            if value is not None and (not isinstance(value, str) or not value.strip()):
                raise ValueError("delivery provenance fields must be non-empty when supplied")


@dataclass
class DeliverySlot:
    slot_id: str
    pose: DeliveryPose
    orientation: tuple[float, float, float]
    safe_margin: float
    allowed_family: tuple[str, ...]
    status: DeliverySlotStatus = DeliverySlotStatus.FREE
    reserved_by_target: str | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.slot_id, str) or not self.slot_id.strip():
            raise ValueError("slot_id must be non-empty")
        if not isinstance(self.pose, DeliveryPose):
            raise TypeError("pose must be DeliveryPose")
        if len(self.orientation) != 3 or any(not math.isfinite(value) for value in self.orientation):
            raise ValueError("orientation must be a finite roll/pitch/yaw tuple")
        if not math.isfinite(self.safe_margin) or self.safe_margin <= 0.0:
            raise ValueError("safe_margin must be finite and positive")
        if not self.allowed_family:
            raise ValueError("allowed_family cannot be empty")
        if not isinstance(self.status, DeliverySlotStatus):
            self.status = DeliverySlotStatus(self.status)


class DeliveryPlatformModel:
    def __init__(
        self,
        slots: tuple[DeliverySlot, ...],
        *,
        frame_id: str,
        pose_source: str,
        platform_pose: DeliveryPlatformPose | None,
        delivery_max_linear_velocity: float,
        validation_status: str,
    ) -> None:
        if len(slots) < 5:
            raise ValueError("delivery platform must provide at least five slots")
        if len({slot.slot_id for slot in slots}) != len(slots):
            raise ValueError("delivery slot ids must be unique")
        positions = {(slot.pose.x, slot.pose.y, slot.pose.z) for slot in slots}
        if len(positions) != len(slots):
            raise ValueError("delivery slot poses must be distinct")
        if not math.isfinite(delivery_max_linear_velocity) or not 0.0 < delivery_max_linear_velocity < 0.45:
            raise ValueError("delivery velocity must be positive and below normal 0.45 m/s")
        self.slots = list(slots)
        self.frame_id = frame_id
        self.pose_source = pose_source
        self.platform_pose = platform_pose
        self.delivery_max_linear_velocity = float(delivery_max_linear_velocity)
        self.validation_status = validation_status

    @classmethod
    def load(cls, path: str | Path | None = None) -> "DeliveryPlatformModel":
        config_path = Path(path) if path is not None else Path(__file__).resolve().parents[1] / "config" / "delivery_platform.yaml"
        payload = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        raw_platform = payload.get("platform") if isinstance(payload, dict) else None
        if not isinstance(raw_platform, dict) or not isinstance(raw_platform.get("slots"), dict):
            raise ValueError("delivery platform config is invalid")
        frame_id = str(raw_platform["frame_id"])
        slots = []
        for slot_id, raw in raw_platform["slots"].items():
            offset = tuple(float(value) for value in raw["offset"])
            orientation = tuple(float(value) for value in raw["orientation"])
            slots.append(
                DeliverySlot(
                    slot_id=slot_id,
                    pose=DeliveryPose(*offset, *orientation, frame_id),
                    orientation=orientation,
                    safe_margin=float(raw["safe_margin"]),
                    allowed_family=tuple(raw["allowed_family"]),
                )
            )
        raw_world = raw_platform.get("world_pose")
        anchor = None
        if raw_world is not None:
            anchor_pose = DeliveryPose(
                float(raw_world["x"]), float(raw_world["y"]), float(raw_world.get("z", 0.0)),
                float(raw_world.get("roll", 0.0)), float(raw_world.get("pitch", 0.0)), float(raw_world["yaw"]),
                str(raw_world.get("frame_id", "world")),
            )
            anchor = DeliveryPlatformPose(
                anchor_pose, str(raw_platform["pose_source"]), 0.0, 1.0
            )
        return cls(
            tuple(slots),
            frame_id=frame_id,
            pose_source=str(raw_platform["pose_source"]),
            platform_pose=anchor,
            delivery_max_linear_velocity=float(raw_platform["delivery_max_linear_velocity"]),
            validation_status=str(raw_platform["validation_status"]),
        )

    @property
    def navigation_ready(self) -> bool:
        return self.platform_pose is not None

    def get(self, slot_id: str) -> DeliverySlot:
        for slot in self.slots:
            if slot.slot_id == slot_id:
                return slot
        raise KeyError(slot_id)

    def available(self, family: str) -> tuple[DeliverySlot, ...]:
        return tuple(
            slot for slot in self.slots
            if slot.status is DeliverySlotStatus.FREE and family in slot.allowed_family
        )

    def resolve_world_pose(self, slot_id: str) -> DeliveryPose:
        if self.platform_pose is None:
            raise RuntimeError("DELIVERY_PLATFORM_POSE_UNKNOWN")
        slot = self.get(slot_id)
        anchor = self.platform_pose.pose
        c, s = math.cos(anchor.yaw), math.sin(anchor.yaw)
        x = anchor.x + c * slot.pose.x - s * slot.pose.y
        y = anchor.y + s * slot.pose.x + c * slot.pose.y
        return DeliveryPose(
            x, y, anchor.z + slot.pose.z,
            anchor.roll + slot.pose.roll,
            anchor.pitch + slot.pose.pitch,
            anchor.yaw + slot.pose.yaw,
            anchor.frame_id,
        )
