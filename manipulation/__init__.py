"""Safety-gated manipulation domain models for M4."""

from manipulation.grasp_controller import GraspActionResult, GraspController, GraspPhase, GraspPrecheck
from manipulation.interlock import MotionInterlock
from manipulation.profiles import GraspProfile, GraspProfileDatabase, ValidationStatus
from manipulation.verification import GraspEvidence, GraspVerification, GraspVerificationResult, VerificationStatus
from manipulation.visual_evidence import (
    CarryEvidence, CarryMonitor, CarryMonitorResult, CarryStatus,
    ObjectFollowAnalyzer, ObjectFollowEvidence, PreGraspEvidence,
    ShelfVacancyAnalyzer, ShelfVacancyEvidence, VisualPoseSample,
)
from manipulation.evidence_recorder import (
    CarryDecisionGate, EvidenceManipulationState, GraspDetectionEvidence,
    GraspEvidenceRecorder, GraspEvidenceSample, OcclusionDecision,
    OcclusionEvidencePolicy,
)
from manipulation.gripper_geometry import (
    GripperGeometry, ObjectDisplacementGuard, ObjectDisplacementResult,
    ObjectDisplacementStatus, PreCloseAlignmentCheck, PreCloseAlignmentResult,
    PreCloseAlignmentStatus,
)
from manipulation.slot_relative_displacement import (
    DisplacementClassification, ObservationQuality, SlotRelativeDisplacementEstimator,
    SlotRelativeDisplacementResult, SlotRelativeObservation,
)

__all__ = [
    "GraspActionResult", "GraspController", "GraspPhase", "GraspPrecheck",
    "MotionInterlock", "GraspProfile", "GraspProfileDatabase", "ValidationStatus",
    "GraspEvidence", "GraspVerification", "GraspVerificationResult", "VerificationStatus",
    "CarryEvidence", "CarryMonitor", "CarryMonitorResult", "CarryStatus",
    "ObjectFollowAnalyzer", "ObjectFollowEvidence", "PreGraspEvidence",
    "ShelfVacancyAnalyzer", "ShelfVacancyEvidence", "VisualPoseSample",
    "CarryDecisionGate", "EvidenceManipulationState", "GraspDetectionEvidence",
    "GraspEvidenceRecorder", "GraspEvidenceSample", "OcclusionDecision",
    "OcclusionEvidencePolicy",
    "GripperGeometry", "ObjectDisplacementGuard", "ObjectDisplacementResult",
    "ObjectDisplacementStatus", "PreCloseAlignmentCheck", "PreCloseAlignmentResult",
    "PreCloseAlignmentStatus",
    "DisplacementClassification", "ObservationQuality",
    "SlotRelativeDisplacementEstimator", "SlotRelativeDisplacementResult",
    "SlotRelativeObservation",
]
