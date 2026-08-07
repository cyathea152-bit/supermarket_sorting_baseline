"""Evidence-based grasp verification; a close command is never proof."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class VerificationStatus(str, Enum):
    CONFIRMED = "CONFIRMED"
    FAILED = "FAILED"
    UNCERTAIN = "UNCERTAIN"


@dataclass(frozen=True)
class GraspEvidence:
    gripper_position: float | None = None
    close_command_sent: bool = False
    nonzero_gripper_gap: bool | None = None
    source_slot_empty: bool | None = None
    object_lifted: bool | None = None
    held_after_lift: bool | None = None
    wrist_visual_confirmed: bool | None = None
    dropped_during_transport: bool | None = None


@dataclass(frozen=True)
class GraspVerificationResult:
    status: VerificationStatus
    reason: str
    evidence_count: int


class GraspVerification:
    def evaluate(self, evidence: GraspEvidence) -> GraspVerificationResult:
        if not isinstance(evidence, GraspEvidence):
            raise TypeError("evidence must be GraspEvidence")
        if evidence.gripper_position is not None and not math.isfinite(evidence.gripper_position):
            return GraspVerificationResult(VerificationStatus.FAILED, "INVALID_GRIPPER_POSITION", 0)
        values = (
            evidence.nonzero_gripper_gap,
            evidence.source_slot_empty,
            evidence.object_lifted,
            evidence.held_after_lift,
            evidence.wrist_visual_confirmed,
        )
        positives = sum(value is True for value in values)
        negatives = sum(value is False for value in values)
        if evidence.dropped_during_transport is True:
            return GraspVerificationResult(VerificationStatus.FAILED, "DROPPED_DURING_TRANSPORT", positives + negatives)
        if negatives:
            return GraspVerificationResult(VerificationStatus.FAILED, "NEGATIVE_GRASP_EVIDENCE", positives + negatives)
        if evidence.close_command_sent and evidence.nonzero_gripper_gap is True and evidence.source_slot_empty is True and evidence.object_lifted is True and evidence.held_after_lift is True and evidence.wrist_visual_confirmed in (True, None):
            return GraspVerificationResult(VerificationStatus.CONFIRMED, "MULTI_SENSOR_CONFIRMED", positives + negatives)
        return GraspVerificationResult(VerificationStatus.UNCERTAIN, "INSUFFICIENT_GRASP_EVIDENCE", positives + negatives)
