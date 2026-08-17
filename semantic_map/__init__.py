"""Semantic object and shelf-slot tracking for M3/M4."""

from semantic_map.map import SemanticMap, SemanticMapUpdate
from semantic_map.object_instance import ObjectInstance, ObjectStatus
from semantic_map.shelf_slot import (
    ShelfSlot,
    all_shelf_slots,
    aruco_id_to_slot,
    slot_to_aruco_id,
)
from semantic_map.slot_association import (
    PoseSample,
    SlotAssociation,
    SlotAssociationResult,
    SlotAssociationStatus,
    SlotKindBelief,
)
from semantic_map.shelf_observation import (
    ArucoCoverageMatrix,
    HeadScanSafetyGate,
    MarkerCoverageObservation,
    ObservationWorldPose,
    OBSERVATION_POSE_SOURCES,
    ShelfObservationPose,
    load_shelf_observation_poses,
)
from semantic_map.slot_projection import PublicSlotProjector, SlotProjectionResult

__all__ = [
    "ObjectInstance", "ObjectStatus", "SemanticMap", "SemanticMapUpdate",
    "ShelfSlot", "all_shelf_slots", "aruco_id_to_slot", "slot_to_aruco_id",
    "PoseSample", "SlotAssociation", "SlotAssociationResult",
    "SlotAssociationStatus", "SlotKindBelief",
    "ArucoCoverageMatrix", "HeadScanSafetyGate", "MarkerCoverageObservation",
    "ObservationWorldPose",
    "OBSERVATION_POSE_SOURCES", "ShelfObservationPose",
    "load_shelf_observation_poses",
    "PublicSlotProjector", "SlotProjectionResult",
]
