"""Pure business state machine for one verified pick-deliver cycle."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from core.task import TargetStatus, TaskManager
from delivery import (
    DeliveryReservation,
    DeliveryReservationManager,
    DeliveryVerificationResult,
    DeliveryVerificationStatus,
)
from manipulation import GraspVerificationResult, VerificationStatus
from semantic_map import ObjectInstance, ObjectStatus


class SingleItemState(str, Enum):
    SEARCHING = "SEARCHING"
    FOUND = "FOUND"
    RESERVED = "RESERVED"
    NAVIGATING_TO_PICK = "NAVIGATING_TO_PICK"
    VERIFYING_PICK = "VERIFYING_PICK"
    GRASPING = "GRASPING"
    VERIFYING_GRASP = "VERIFYING_GRASP"
    CARRYING = "CARRYING"
    NAVIGATING_TO_DELIVERY = "NAVIGATING_TO_DELIVERY"
    VERIFYING_DELIVERY_SLOT = "VERIFYING_DELIVERY_SLOT"
    PLACING = "PLACING"
    VERIFYING_DELIVERY = "VERIFYING_DELIVERY"
    DONE = "DONE"
    FAILED = "FAILED"
    UNCERTAIN = "UNCERTAIN"


class MissionTransitionError(ValueError):
    pass


@dataclass(frozen=True)
class MissionEvent:
    previous: SingleItemState
    current: SingleItemState
    reason: str


_ALLOWED: dict[SingleItemState, frozenset[SingleItemState]] = {
    SingleItemState.SEARCHING: frozenset({SingleItemState.FOUND, SingleItemState.FAILED}),
    SingleItemState.FOUND: frozenset({SingleItemState.RESERVED, SingleItemState.SEARCHING, SingleItemState.FAILED}),
    SingleItemState.RESERVED: frozenset({SingleItemState.NAVIGATING_TO_PICK, SingleItemState.SEARCHING, SingleItemState.FAILED}),
    SingleItemState.NAVIGATING_TO_PICK: frozenset({SingleItemState.VERIFYING_PICK, SingleItemState.SEARCHING, SingleItemState.FAILED}),
    SingleItemState.VERIFYING_PICK: frozenset({SingleItemState.GRASPING, SingleItemState.SEARCHING, SingleItemState.FAILED}),
    SingleItemState.GRASPING: frozenset({SingleItemState.VERIFYING_GRASP, SingleItemState.SEARCHING, SingleItemState.FAILED}),
    SingleItemState.VERIFYING_GRASP: frozenset({SingleItemState.CARRYING, SingleItemState.SEARCHING, SingleItemState.UNCERTAIN, SingleItemState.FAILED}),
    SingleItemState.CARRYING: frozenset({SingleItemState.NAVIGATING_TO_DELIVERY, SingleItemState.FAILED}),
    SingleItemState.NAVIGATING_TO_DELIVERY: frozenset({SingleItemState.VERIFYING_DELIVERY_SLOT, SingleItemState.FAILED}),
    SingleItemState.VERIFYING_DELIVERY_SLOT: frozenset({SingleItemState.PLACING, SingleItemState.UNCERTAIN, SingleItemState.FAILED}),
    SingleItemState.PLACING: frozenset({SingleItemState.VERIFYING_DELIVERY, SingleItemState.FAILED}),
    SingleItemState.VERIFYING_DELIVERY: frozenset({SingleItemState.DONE, SingleItemState.UNCERTAIN, SingleItemState.FAILED}),
    SingleItemState.UNCERTAIN: frozenset({SingleItemState.VERIFYING_GRASP, SingleItemState.VERIFYING_DELIVERY, SingleItemState.SEARCHING, SingleItemState.FAILED}),
    SingleItemState.FAILED: frozenset({SingleItemState.SEARCHING}),
    SingleItemState.DONE: frozenset(),
}


class SingleItemMission:
    """Coordinate domain components without publishing velocity or arm commands."""

    def __init__(
        self,
        task_manager: TaskManager,
        reservations: DeliveryReservationManager,
    ) -> None:
        if task_manager.current_target is None or task_manager.current_target.status is not TargetStatus.SEARCHING:
            raise ValueError("TaskManager must have a SEARCHING current target")
        self.task_manager = task_manager
        self.reservations = reservations
        self.state = SingleItemState.SEARCHING
        self.instance: ObjectInstance | None = None
        self.reservation: DeliveryReservation | None = None
        self.events: list[MissionEvent] = []
        self.failure_reason = ""

    @property
    def target(self):
        return self.task_manager.current_target

    def found(self, instance: ObjectInstance) -> MissionEvent:
        if instance.kind != self.target.kind:
            raise ValueError("found instance kind does not match task target")
        if instance.status not in (ObjectStatus.SLOT_CONFIRMED, ObjectStatus.GRASPABLE):
            raise ValueError("found instance lacks slot evidence")
        self.instance = instance
        self.task_manager.transition_current(TargetStatus.FOUND)
        return self._transition(SingleItemState.FOUND, "MATCHING_INSTANCE_FOUND")

    def reserve(self, *, grasp_family: str) -> MissionEvent:
        if self.instance is None:
            raise MissionTransitionError("no instance selected")
        self.reservation = self.reservations.reserve(
            self.instance,
            target_id=self.target.id,
            grasp_family=grasp_family,
        )
        return self._transition(SingleItemState.RESERVED, "ITEM_AND_DELIVERY_SLOT_RESERVED")

    def navigate_to_pick(self) -> MissionEvent:
        return self._transition(SingleItemState.NAVIGATING_TO_PICK, "PICK_NAVIGATION_STARTED")

    def arrived_for_pick(self) -> MissionEvent:
        return self._transition(SingleItemState.VERIFYING_PICK, "PICK_APPROACH_REACHED")

    def begin_grasp(self) -> MissionEvent:
        self.task_manager.transition_current(TargetStatus.PICKING)
        return self._transition(SingleItemState.GRASPING, "FRESH_PICK_VERIFICATION_PASSED")

    def verify_grasp(self, result: GraspVerificationResult) -> MissionEvent:
        self._transition(SingleItemState.VERIFYING_GRASP, "GRASP_ACTION_COMPLETE")
        if result.status is VerificationStatus.CONFIRMED:
            self.task_manager.transition_current(TargetStatus.DELIVERING)
            return self._transition(SingleItemState.CARRYING, result.reason)
        if result.status is VerificationStatus.UNCERTAIN:
            return self._transition(SingleItemState.UNCERTAIN, result.reason)
        return self.fail_pick(result.reason)

    def navigate_to_delivery(self) -> MissionEvent:
        return self._transition(SingleItemState.NAVIGATING_TO_DELIVERY, "DELIVERY_NAVIGATION_STARTED")

    def arrived_for_delivery(self) -> MissionEvent:
        return self._transition(SingleItemState.VERIFYING_DELIVERY_SLOT, "DELIVERY_APPROACH_REACHED")

    def begin_place(self, *, slot_empty: bool) -> MissionEvent:
        if not slot_empty:
            return self._transition(SingleItemState.UNCERTAIN, "RESERVED_SLOT_NOT_EMPTY")
        return self._transition(SingleItemState.PLACING, "RESERVED_SLOT_EMPTY")

    def verify_delivery(self, result: DeliveryVerificationResult) -> MissionEvent:
        self._transition(SingleItemState.VERIFYING_DELIVERY, "RELEASE_ACTION_COMPLETE")
        if result.status is DeliveryVerificationStatus.CONFIRMED:
            if self.reservation is None:
                raise MissionTransitionError("delivery has no reservation")
            self.reservations.mark_occupied(self.reservation.reservation_id)
            self.task_manager.transition_current(TargetStatus.DONE)
            return self._transition(SingleItemState.DONE, result.reason)
        if result.status is DeliveryVerificationStatus.UNCERTAIN:
            return self._transition(SingleItemState.UNCERTAIN, result.reason)
        self.failure_reason = result.reason
        return self._transition(SingleItemState.FAILED, result.reason)

    def fail_pick(self, reason: str) -> MissionEvent:
        if self.instance is not None:
            self.reservations.release_for_instance(self.instance)
            self.instance.status = ObjectStatus.FAILED_FOR_PICK
        self.reservation = None
        self.failure_reason = reason
        # A failed instance returns the target to search; it does not fail the task.
        current_status = self.target.status
        if current_status is TargetStatus.PICKING:
            self.task_manager.transition_current(TargetStatus.FOUND)
            current_status = self.target.status
        if current_status is TargetStatus.FOUND:
            self.task_manager.transition_current(TargetStatus.SEARCHING)
        self.instance = None
        if self.state is SingleItemState.VERIFYING_GRASP:
            self._transition(SingleItemState.SEARCHING, reason)
            return self.events[-1]
        return self._transition(SingleItemState.SEARCHING, reason)

    def _transition(self, new_state: SingleItemState, reason: str) -> MissionEvent:
        if new_state not in _ALLOWED[self.state]:
            raise MissionTransitionError(f"invalid mission transition: {self.state.value} -> {new_state.value}")
        event = MissionEvent(self.state, new_state, reason)
        self.state = new_state
        self.events.append(event)
        return event
