"""Atomic item and delivery-slot reservation before grasping."""

from __future__ import annotations

from dataclasses import dataclass

from delivery.model import DeliveryPlatformModel, DeliverySlot, DeliverySlotStatus
from semantic_map import ObjectInstance, ObjectStatus


@dataclass(frozen=True)
class DeliveryReservation:
    reservation_id: str
    instance_id: str
    target_id: str
    slot_id: str


class DeliveryReservationManager:
    def __init__(self, platform: DeliveryPlatformModel) -> None:
        if not isinstance(platform, DeliveryPlatformModel):
            raise TypeError("platform must be DeliveryPlatformModel")
        self.platform = platform
        self._reservations: dict[str, DeliveryReservation] = {}
        self._counter = 1

    def reserve(
        self,
        instance: ObjectInstance,
        *,
        target_id: str,
        grasp_family: str,
    ) -> DeliveryReservation:
        if instance.reservation_id is not None:
            raise ValueError("instance is already reserved")
        available = self.platform.available(grasp_family)
        if not available:
            raise RuntimeError("NO_DELIVERY_SLOT_AVAILABLE")
        slot = available[0]
        reservation_id = f"delivery-reservation-{self._counter:04d}"
        self._counter += 1
        reservation = DeliveryReservation(
            reservation_id, instance.instance_id, target_id, slot.slot_id
        )
        slot.status = DeliverySlotStatus.RESERVED
        slot.reserved_by_target = target_id
        instance.status = ObjectStatus.RESERVED
        instance.reservation_id = reservation_id
        self._reservations[reservation_id] = reservation
        return reservation

    def release_for_instance(self, instance: ObjectInstance) -> bool:
        reservation_id = instance.reservation_id
        if reservation_id is None:
            return False
        reservation = self._reservations.pop(reservation_id, None)
        instance.reservation_id = None
        if reservation is None:
            return False
        slot = self.platform.get(reservation.slot_id)
        if slot.status is DeliverySlotStatus.RESERVED:
            slot.status = DeliverySlotStatus.FREE
            slot.reserved_by_target = None
        if instance.status is ObjectStatus.RESERVED:
            instance.status = ObjectStatus.GRASPABLE
        return True

    def mark_occupied(self, reservation_id: str) -> DeliverySlot:
        reservation = self._reservations.pop(reservation_id)
        slot = self.platform.get(reservation.slot_id)
        slot.status = DeliverySlotStatus.OCCUPIED
        return slot

    def reservation_for(self, instance: ObjectInstance) -> DeliveryReservation | None:
        return self._reservations.get(instance.reservation_id or "")
