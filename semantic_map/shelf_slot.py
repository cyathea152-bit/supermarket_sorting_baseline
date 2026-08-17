"""Public shelf-slot model and the reversible 0..44 ArUco mapping."""

from __future__ import annotations

import math
from dataclasses import dataclass

from core.perception import ObjectPose

SHELVES = ("A", "B", "C", "D", "E")
LAYERS = (1, 2, 3)
COLUMNS = (1, 2, 3)
MIN_ARUCO_ID = 0
MAX_ARUCO_ID = 44


@dataclass(frozen=True)
class ShelfSlot:
    """A physical slot; it contains no product/category field."""

    aruco_id: int
    shelf: str
    layer: int
    column: int
    slot_key: str
    marker_pose: ObjectPose | None = None
    observation_timestamp: float = 0.0
    confidence: float = 0.0

    def __post_init__(self) -> None:
        if type(self.aruco_id) is not int or not MIN_ARUCO_ID <= self.aruco_id <= MAX_ARUCO_ID:
            raise ValueError("aruco_id must be an integer in [0, 44]")
        if self.shelf not in SHELVES:
            raise ValueError(f"shelf must be one of {SHELVES}")
        if self.layer not in LAYERS or self.column not in COLUMNS:
            raise ValueError("layer and column must be in [1, 3]")
        expected = f"{self.shelf}_L{self.layer}_C{self.column}"
        if self.slot_key != expected:
            raise ValueError(f"slot_key must be {expected}")
        if self.marker_pose is not None and not isinstance(self.marker_pose, ObjectPose):
            raise TypeError("marker_pose must be an ObjectPose or None")
        if not math.isfinite(self.observation_timestamp) or self.observation_timestamp < 0.0:
            raise ValueError("observation_timestamp must be finite and non-negative")
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("slot confidence must be finite and in [0, 1]")


def slot_to_aruco_id(shelf: str, layer: int, column: int) -> int:
    """Map shelf A..E and one-based L/C coordinates to an ArUco ID."""

    if shelf not in SHELVES:
        raise ValueError(f"shelf must be one of {SHELVES}")
    if layer not in LAYERS or column not in COLUMNS:
        raise ValueError("layer and column must be in [1, 3]")
    shelf_index = SHELVES.index(shelf)
    local_index = (layer - 1) * 3 + (column - 1)
    return shelf_index * 9 + local_index


def aruco_id_to_slot(
    aruco_id: int,
    *,
    marker_pose: ObjectPose | None = None,
    observation_timestamp: float = 0.0,
    confidence: float = 0.0,
) -> ShelfSlot:
    """Map an ArUco ID to a slot without assigning a product kind."""

    if type(aruco_id) is not int or not MIN_ARUCO_ID <= aruco_id <= MAX_ARUCO_ID:
        raise ValueError("aruco_id must be an integer in [0, 44]")
    shelf = SHELVES[aruco_id // 9]
    local_index = aruco_id % 9
    layer = local_index // 3 + 1
    column = local_index % 3 + 1
    return ShelfSlot(
        aruco_id=aruco_id,
        shelf=shelf,
        layer=layer,
        column=column,
        slot_key=f"{shelf}_L{layer}_C{column}",
        marker_pose=marker_pose,
        observation_timestamp=observation_timestamp,
        confidence=confidence,
    )


def all_shelf_slots() -> tuple[ShelfSlot, ...]:
    return tuple(aruco_id_to_slot(index) for index in range(MIN_ARUCO_ID, MAX_ARUCO_ID + 1))
