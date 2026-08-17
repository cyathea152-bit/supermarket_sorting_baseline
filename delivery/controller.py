"""Transport-neutral place sequence; never publishes base velocity."""

from __future__ import annotations

from enum import Enum

from delivery.model import DeliverySlot, DeliverySlotStatus
from delivery.verification import DeliveryEvidence, DeliveryVerification, DeliveryVerificationResult, DeliveryVerificationStatus
from semantic_map import ObjectInstance, ObjectStatus


class DeliveryPhase(str, Enum):
    VERIFY_DELIVERY_SLOT = "VERIFY_DELIVERY_SLOT"
    PREPLACE = "PREPLACE"
    LOWER = "LOWER"
    OPEN_GRIPPER = "OPEN_GRIPPER"
    RELEASE = "RELEASE"
    RETREAT_ARM = "RETREAT_ARM"
    VERIFY_RELEASE = "VERIFY_RELEASE"
    VERIFY_OCCUPANCY = "VERIFY_OCCUPANCY"
    DONE = "DONE"
    UNCERTAIN = "UNCERTAIN"
    FAILED = "FAILED"


class DeliveryController:
    def __init__(self) -> None:
        self.phase: DeliveryPhase | None = None
        self.instance: ObjectInstance | None = None
        self.slot: DeliverySlot | None = None
        self.verifier = DeliveryVerification()

    def start(self, instance: ObjectInstance, slot: DeliverySlot) -> DeliveryPhase:
        if instance.status is not ObjectStatus.PICKED:
            raise ValueError("delivery requires a confirmed picked instance")
        if slot.status is not DeliverySlotStatus.RESERVED:
            raise ValueError("delivery slot must be reserved")
        self.instance = instance
        self.slot = slot
        self.phase = DeliveryPhase.VERIFY_DELIVERY_SLOT
        return self.phase

    def verify(self, evidence: DeliveryEvidence) -> DeliveryVerificationResult:
        if self.instance is None or self.slot is None:
            raise RuntimeError("no active delivery")
        result = self.verifier.evaluate(evidence)
        if result.status is DeliveryVerificationStatus.CONFIRMED:
            self.phase = DeliveryPhase.DONE
            self.slot.status = DeliverySlotStatus.OCCUPIED
        elif result.status is DeliveryVerificationStatus.FAILED:
            self.phase = DeliveryPhase.FAILED
        else:
            self.phase = DeliveryPhase.UNCERTAIN
            self.slot.status = DeliverySlotStatus.UNCERTAIN
        return result
