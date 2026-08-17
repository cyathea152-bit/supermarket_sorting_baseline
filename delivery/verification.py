"""Instance-, time-, and slot-specific delivery verification."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class DeliveryVerificationStatus(str, Enum):
    CONFIRMED = "CONFIRMED"
    FAILED = "FAILED"
    UNCERTAIN = "UNCERTAIN"


@dataclass(frozen=True)
class DeliveryEvidence:
    instance_id: str
    slot_id: str
    slot_empty_before: bool | None
    held_during_transport: bool | None
    release_command_sent: bool
    new_stable_occupancy: bool | None
    item_not_held_after: bool | None
    observed_instance_id: str | None = None
    same_kind_visible: bool = False
    gripper_open_after: bool | None = None
    arm_retreated: bool | None = None
    observed_slot_id: str | None = None
    platform_pose_matches: bool | None = None


@dataclass(frozen=True)
class DeliveryVerificationResult:
    status: DeliveryVerificationStatus
    reason: str


class DeliveryVerification:
    def evaluate(self, evidence: DeliveryEvidence) -> DeliveryVerificationResult:
        if not isinstance(evidence, DeliveryEvidence):
            raise TypeError("evidence must be DeliveryEvidence")
        if evidence.slot_empty_before is False:
            return DeliveryVerificationResult(DeliveryVerificationStatus.FAILED, "SLOT_NOT_EMPTY_BEFORE_PLACE")
        if evidence.held_during_transport is False:
            return DeliveryVerificationResult(DeliveryVerificationStatus.FAILED, "ITEM_NOT_HELD_DURING_TRANSPORT")
        if not evidence.release_command_sent:
            return DeliveryVerificationResult(DeliveryVerificationStatus.FAILED, "RELEASE_NOT_EXECUTED")
        if evidence.platform_pose_matches is False:
            return DeliveryVerificationResult(DeliveryVerificationStatus.FAILED, "DELIVERY_PLATFORM_MISMATCH")
        if evidence.observed_slot_id is not None and evidence.observed_slot_id != evidence.slot_id:
            return DeliveryVerificationResult(DeliveryVerificationStatus.FAILED, "WRONG_SLOT_OCCUPANCY")
        instance_match = evidence.observed_instance_id == evidence.instance_id
        if (
            evidence.slot_empty_before is True
            and evidence.held_during_transport is True
            and evidence.new_stable_occupancy is True
            and evidence.item_not_held_after is True
            and evidence.gripper_open_after is True
            and evidence.arm_retreated is True
            and evidence.platform_pose_matches is True
            and evidence.observed_slot_id == evidence.slot_id
            and (instance_match or evidence.observed_instance_id is None)
        ):
            return DeliveryVerificationResult(DeliveryVerificationStatus.CONFIRMED, "NEW_SLOT_OCCUPANCY_CONFIRMED")
        # Seeing only an existing object of the same class cannot prove this delivery.
        if evidence.same_kind_visible and evidence.new_stable_occupancy is not True:
            return DeliveryVerificationResult(DeliveryVerificationStatus.UNCERTAIN, "SAME_KIND_IS_NOT_INSTANCE_PROOF")
        return DeliveryVerificationResult(DeliveryVerificationStatus.UNCERTAIN, "DELIVERY_EVIDENCE_INCOMPLETE")
