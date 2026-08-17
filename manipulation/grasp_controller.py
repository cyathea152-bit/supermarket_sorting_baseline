"""Safety-gated, transport-neutral single-item grasp controller."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Callable

from manipulation.interlock import MotionInterlock
from manipulation.profiles import GraspProfileDatabase
from manipulation.verification import GraspEvidence, GraspVerification, GraspVerificationResult, VerificationStatus
from semantic_map import ObjectInstance, ObjectStatus, ShelfSlot


class GraspPhase(str, Enum):
    APPROACH_SLOT = "APPROACH_SLOT"
    ALIGN_MARKER = "ALIGN_MARKER"
    VERIFY_ITEM = "VERIFY_ITEM"
    PREGRASP = "PREGRASP"
    OPEN_GRIPPER = "OPEN_GRIPPER"
    APPROACH_OBJECT = "APPROACH_OBJECT"
    CLOSE_GRIPPER = "CLOSE_GRIPPER"
    LIFT = "LIFT"
    RETREAT = "RETREAT"
    VERIFY_GRASP = "VERIFY_GRASP"
    CARRYING = "CARRYING"
    FAILED = "FAILED"


@dataclass(frozen=True)
class GraspPrecheck:
    observed_aruco_id: int | None
    observed_kind: str | None
    pose_fresh: bool
    ik_solution: tuple[float, ...] | None
    timestamp: float


@dataclass(frozen=True)
class GraspActionResult:
    success: bool
    phase: GraspPhase
    reason: str
    command: tuple[float, ...] | None = None


class GraspController:
    """Produce arm actions only after fresh slot/kind/IK checks.

    This controller has no ROS node and no velocity publisher. A ROS adapter
    may consume returned arm commands; MotionInterlock is engaged during the
    manipulation window.
    """

    def __init__(self, profiles: GraspProfileDatabase, *, interlock: MotionInterlock | None = None, release_reservation: Callable[[ObjectInstance], None] | None = None, step_timeout_sec: float = 10.0) -> None:
        if not isinstance(profiles, GraspProfileDatabase):
            raise TypeError("profiles must be GraspProfileDatabase")
        self.profiles = profiles
        self.interlock = interlock or MotionInterlock()
        self.release_reservation = release_reservation
        if not math.isfinite(step_timeout_sec) or step_timeout_sec <= 0.0:
            raise ValueError("step_timeout_sec must be finite and positive")
        self.step_timeout_sec = float(step_timeout_sec)
        self.verifier = GraspVerification()
        self.phase: GraspPhase | None = None
        self.instance: ObjectInstance | None = None
        self.slot: ShelfSlot | None = None
        self.last_verification: GraspVerificationResult | None = None
        self.phase_started_at = 0.0

    def start(self, instance: ObjectInstance, slot: ShelfSlot, *, precheck: GraspPrecheck) -> GraspActionResult:
        if not isinstance(instance, ObjectInstance) or not isinstance(slot, ShelfSlot):
            raise TypeError("instance and slot types are required")
        profile = self.profiles.get(instance.kind)
        if not profile.enabled:
            return self._failure("PROFILE_DISABLED")
        if instance.status not in (ObjectStatus.GRASPABLE, ObjectStatus.RESERVED):
            return self._failure("INSTANCE_NOT_GRASPABLE")
        if instance.grasp_attempts >= profile.max_attempts:
            instance.status = ObjectStatus.FAILED_FOR_PICK
            return self._failure("MAX_ATTEMPTS_REACHED")
        if precheck.observed_aruco_id != slot.aruco_id:
            return self._failure("WRONG_ARUCO")
        if precheck.observed_kind != instance.kind:
            return self._failure("WRONG_KIND")
        if not precheck.pose_fresh:
            return self._failure("STALE_POSE")
        if not precheck.ik_solution:
            return self._failure("IK_UNREACHABLE")
        self.instance = instance
        self.slot = slot
        instance.grasp_attempts += 1
        self.phase = GraspPhase.APPROACH_SLOT
        self.phase_started_at = float(precheck.timestamp)
        self.last_verification = None
        self.interlock.engage("MANIPULATION_GRASP")
        return GraspActionResult(True, self.phase, "READY", tuple(precheck.ik_solution))

    def issue_close(self, close_command: tuple[float, ...] | None = None) -> GraspActionResult:
        if self.phase is None or self.instance is None:
            return self._failure("NO_ACTIVE_GRASP")
        if self.phase is not GraspPhase.APPROACH_OBJECT:
            return self._failure("OBJECT_APPROACH_NOT_COMPLETE")
        self.phase = GraspPhase.CLOSE_GRIPPER
        return GraspActionResult(True, self.phase, "CLOSE_COMMAND_ONLY", close_command)

    def verify_grasp(self, evidence: GraspEvidence) -> GraspVerificationResult:
        if self.phase is not GraspPhase.CLOSE_GRIPPER:
            result = GraspVerificationResult(VerificationStatus.FAILED, "GRASP_PHASE_INVALID", 0)
        else:
            self.phase = GraspPhase.VERIFY_GRASP
            result = self.verifier.evaluate(evidence)
        self.last_verification = result
        if result.status is VerificationStatus.CONFIRMED:
            self.phase = GraspPhase.CARRYING
            if self.instance is not None:
                self.instance.status = ObjectStatus.PICKED
            self.interlock.release()
        elif result.status is VerificationStatus.FAILED:
            self._abort_instance("GRASP_VERIFICATION_FAILED")
        return result

    @property
    def transport_allowed(self) -> bool:
        return self.phase is GraspPhase.CARRYING and self.last_verification is not None and self.last_verification.status is VerificationStatus.CONFIRMED

    def allow_object_approach(self) -> GraspActionResult:
        return self._advance(GraspPhase.APPROACH_SLOT, GraspPhase.ALIGN_MARKER, "MARKER_ALIGNMENT_REQUIRED")

    def confirm_item(self) -> GraspActionResult:
        return self._advance(GraspPhase.ALIGN_MARKER, GraspPhase.VERIFY_ITEM, "ITEM_CONFIRMATION_REQUIRED")

    def prepare_object(self) -> GraspActionResult:
        return self._advance(GraspPhase.VERIFY_ITEM, GraspPhase.PREGRASP, "PREGRASP")

    def open_gripper(self) -> GraspActionResult:
        return self._advance(GraspPhase.PREGRASP, GraspPhase.OPEN_GRIPPER, "OPEN_GRIPPER")

    def approach_object(self) -> GraspActionResult:
        return self._advance(GraspPhase.OPEN_GRIPPER, GraspPhase.APPROACH_OBJECT, "APPROACH_OBJECT")

    def _advance(self, expected: GraspPhase, next_phase: GraspPhase, reason: str) -> GraspActionResult:
        if self.phase is not expected:
            return self._failure("INVALID_PHASE")
        self.phase = next_phase
        return GraspActionResult(True, next_phase, reason)

    def check_timeout(self, *, now: float) -> GraspActionResult | None:
        if not math.isfinite(now) or now < 0.0:
            raise ValueError("now must be finite and non-negative")
        if self.phase in (None, GraspPhase.CARRYING, GraspPhase.FAILED):
            return None
        if now - self.phase_started_at <= self.step_timeout_sec:
            return None
        self._abort_instance("STEP_TIMEOUT")
        return GraspActionResult(False, GraspPhase.FAILED, "STEP_TIMEOUT")

    def _failure(self, reason: str) -> GraspActionResult:
        self.phase = GraspPhase.FAILED
        self.interlock.release()
        return GraspActionResult(False, GraspPhase.FAILED, reason)

    def _abort_instance(self, reason: str) -> None:
        if self.instance is not None:
            self.instance.status = ObjectStatus.FAILED_FOR_PICK
            self.instance.reservation_id = None
            if self.release_reservation is not None:
                self.release_reservation(self.instance)
        self.phase = GraspPhase.FAILED
        self.interlock.release()
