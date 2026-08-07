"""Legally sourced platform anchors, generated slots, and observation checks."""

from __future__ import annotations

from dataclasses import dataclass
import math

from delivery.model import DeliveryPlatformPose, DeliveryPose, DeliverySlot


@dataclass(frozen=True)
class PlatformDimensions:
    width: float
    depth: float
    safe_margin: float
    slot_clearance: float

    def __post_init__(self) -> None:
        values = (self.width, self.depth, self.safe_margin, self.slot_clearance)
        if any(not math.isfinite(value) or value <= 0.0 for value in values):
            raise ValueError("platform dimensions must be finite and positive")
        if 2.0 * self.safe_margin >= min(self.width, self.depth):
            raise ValueError("safe margin leaves no usable platform area")


@dataclass(frozen=True)
class PlatformAnchorProvenance:
    pose_source: str
    source_document: str
    source_section: str
    calibration_method: str

    def __post_init__(self) -> None:
        values = (self.pose_source, self.source_document, self.source_section, self.calibration_method)
        if any(not isinstance(value, str) or not value.strip() for value in values):
            raise ValueError("delivery pose provenance must be complete")
        allowed = {"OFFICIAL_PUBLIC_CONFIGURATION", "PUBLIC_SENSOR_CALIBRATION", "RUNTIME_PUBLIC_SENSOR_LOCALIZATION"}
        if self.pose_source not in allowed:
            raise ValueError("delivery pose source is not an allowed public source")


@dataclass(frozen=True)
class PlatformObservation:
    pose: DeliveryPose
    timestamp: float
    confidence: float


@dataclass(frozen=True)
class PlatformMatchResult:
    matches: bool
    position_error_m: float
    yaw_error_rad: float
    reason: str


class DeliveryPlatformCalibrator:
    @staticmethod
    def generate_slots(
        dimensions: PlatformDimensions,
        *,
        allowed_family: tuple[str, ...],
        frame_id: str = "delivery_platform",
    ) -> tuple[DeliverySlot, ...]:
        if not allowed_family:
            raise ValueError("allowed_family cannot be empty")
        usable_w = dimensions.width - 2.0 * dimensions.safe_margin
        usable_d = dimensions.depth - 2.0 * dimensions.safe_margin
        # Three positions on the back row and two on the front row. All
        # offsets derive from measured dimensions, never hand-written world XYZ.
        x_three = (-usable_w / 3.0, 0.0, usable_w / 3.0)
        x_two = (-usable_w / 6.0, usable_w / 6.0)
        y_rows = (-usable_d / 4.0, usable_d / 4.0)
        offsets = [(x, y_rows[0]) for x in x_three] + [(x, y_rows[1]) for x in x_two]
        slots = []
        for index, (x, y) in enumerate(offsets, start=1):
            slots.append(
                DeliverySlot(
                    slot_id=f"slot_{index}",
                    pose=DeliveryPose(x, y, 0.0, 0.0, 0.0, 0.0, frame_id),
                    orientation=(0.0, 0.0, 0.0),
                    safe_margin=dimensions.slot_clearance,
                    allowed_family=allowed_family,
                )
            )
        DeliveryPlatformCalibrator.validate_slots(slots, dimensions)
        return tuple(slots)

    @staticmethod
    def validate_slots(slots: list[DeliverySlot] | tuple[DeliverySlot, ...], dimensions: PlatformDimensions) -> None:
        x_limit = dimensions.width / 2.0 - dimensions.safe_margin
        y_limit = dimensions.depth / 2.0 - dimensions.safe_margin
        for slot in slots:
            if abs(slot.pose.x) > x_limit or abs(slot.pose.y) > y_limit:
                raise ValueError("delivery slot exceeds platform safe bounds")
        for index, first in enumerate(slots):
            for second in slots[index + 1:]:
                distance = math.hypot(first.pose.x - second.pose.x, first.pose.y - second.pose.y)
                if distance < first.safe_margin + second.safe_margin:
                    raise ValueError("delivery slots overlap")

    @staticmethod
    def validate_observation(
        anchor: DeliveryPlatformPose,
        observation: PlatformObservation,
        *,
        maximum_position_error_m: float = 0.08,
        maximum_yaw_error_rad: float = 0.15,
    ) -> PlatformMatchResult:
        dx = anchor.pose.x - observation.pose.x
        dy = anchor.pose.y - observation.pose.y
        position_error = math.hypot(dx, dy)
        yaw_error = abs((anchor.pose.yaw - observation.pose.yaw + math.pi) % (2.0 * math.pi) - math.pi)
        matches = position_error <= maximum_position_error_m and yaw_error <= maximum_yaw_error_rad
        return PlatformMatchResult(
            matches,
            position_error,
            yaw_error,
            "PLATFORM_POSE_MATCH" if matches else "DELIVERY_PLATFORM_MISMATCH",
        )
