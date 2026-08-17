"""Public-sensor shelf observation poses and honest ArUco coverage accounting."""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
from datetime import datetime
import math
from pathlib import Path
from typing import Iterable

import yaml

from semantic_map.shelf_slot import SHELVES, aruco_id_to_slot


OBSERVATION_POSE_SOURCES = frozenset(
    {"PUBLIC_SENSOR_CALIBRATION", "MANUALLY_VALIDATED_PUBLIC_POSE"}
)


@dataclass(frozen=True)
class ObservationWorldPose:
    x: float
    y: float
    yaw: float

    def __post_init__(self) -> None:
        if any(not math.isfinite(value) for value in (self.x, self.y, self.yaw)):
            raise ValueError("observation world pose must be finite")


@dataclass(frozen=True)
class ShelfObservationPose:
    """A robot observation pose. It deliberately contains no product position."""

    name: str
    world_pose: ObservationWorldPose
    shelf: str
    allowed_head_pan_range: tuple[float, float]
    allowed_head_tilt_range: tuple[float, float]
    minimum_clearance: float
    visible_marker_ids_observed: tuple[int, ...]
    source: str
    calibrated_at: str
    confidence: float

    def __post_init__(self) -> None:
        if not self.name.strip() or not isinstance(self.world_pose, ObservationWorldPose):
            raise ValueError("observation pose requires a name and world pose")
        if self.shelf not in SHELVES:
            raise ValueError(f"shelf must be one of {SHELVES}")
        if self.source not in OBSERVATION_POSE_SOURCES:
            raise ValueError("observation pose must have public provenance")
        if any(not math.isfinite(value) for value in (*self.allowed_head_pan_range, *self.allowed_head_tilt_range)):
            raise ValueError("head ranges must be finite")
        if self.allowed_head_pan_range[0] > self.allowed_head_pan_range[1] or self.allowed_head_tilt_range[0] > self.allowed_head_tilt_range[1]:
            raise ValueError("head ranges must be ordered")
        if not math.isfinite(self.minimum_clearance) or self.minimum_clearance < 0.55:
            raise ValueError("minimum clearance cannot be below the M2 emergency distance")
        marker_ids = tuple(sorted(set(self.visible_marker_ids_observed)))
        if any(type(marker_id) is not int or marker_id not in range(45) for marker_id in marker_ids):
            raise ValueError("visible marker IDs must be integers in [0, 44]")
        if not self.calibrated_at.strip():
            raise ValueError("calibrated_at is required")
        try:
            datetime.fromisoformat(self.calibrated_at.replace("Z", "+00:00"))
        except ValueError as exc:
            raise ValueError("calibrated_at must be ISO-8601") from exc
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be finite and in [0, 1]")
        object.__setattr__(self, "visible_marker_ids_observed", marker_ids)

    def as_dict(self) -> dict:
        return {
            "name": self.name,
            "world_pose": {
                "x": self.world_pose.x,
                "y": self.world_pose.y,
                "yaw": self.world_pose.yaw,
                "frame_id": "world",
            },
            "shelf": self.shelf,
            "allowed_head_pan_range": list(self.allowed_head_pan_range),
            "allowed_head_tilt_range": list(self.allowed_head_tilt_range),
            "minimum_clearance": self.minimum_clearance,
            "visible_marker_ids_observed": list(self.visible_marker_ids_observed),
            "source": self.source,
            "calibrated_at": self.calibrated_at,
            "confidence": self.confidence,
        }


def load_shelf_observation_poses(path: str | Path) -> tuple[ShelfObservationPose, ...]:
    payload = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    poses = []
    for item in payload.get("shelf_observation_poses", ()):
        world = item["world_pose"]
        if world.get("frame_id", "world") != "world":
            raise ValueError("shelf observation pose frame must be world")
        poses.append(
            ShelfObservationPose(
                name=item["name"],
                world_pose=ObservationWorldPose(float(world["x"]), float(world["y"]), float(world["yaw"])),
                shelf=item["shelf"],
                allowed_head_pan_range=tuple(map(float, item["allowed_head_pan_range"])),
                allowed_head_tilt_range=tuple(map(float, item["allowed_head_tilt_range"])),
                minimum_clearance=float(item["minimum_clearance"]),
                visible_marker_ids_observed=tuple(item.get("visible_marker_ids_observed", ())),
                source=item["source"],
                calibrated_at=item["calibrated_at"],
                confidence=float(item["confidence"]),
            )
        )
    return tuple(poses)


@dataclass(frozen=True)
class MarkerCoverageObservation:
    aruco_id: int
    observation_pose: str
    frame_id: str
    stable: bool
    pixel_edge: float
    pose_variance: float
    view_distance: float
    head_pan: float
    head_tilt: float
    evidence_png: str | None = None

    def __post_init__(self) -> None:
        if type(self.aruco_id) is not int or self.aruco_id not in range(45):
            raise ValueError("coverage ArUco ID must be in [0, 44]")
        if not self.observation_pose.strip() or not self.frame_id.strip():
            raise ValueError("coverage observation requires pose and frame IDs")
        numeric = (self.pixel_edge, self.pose_variance, self.view_distance, self.head_pan, self.head_tilt)
        if any(not math.isfinite(value) for value in numeric):
            raise ValueError("coverage observation values must be finite")
        if self.pixel_edge <= 0.0 or self.pose_variance < 0.0 or self.view_distance <= 0.0:
            raise ValueError("coverage geometry must be positive")


@dataclass
class _CoverageEntry:
    observation_poses: set[str] = field(default_factory=set)
    frame_count: int = 0
    stable_frame_count: int = 0
    min_pixel_edge: float = math.inf
    max_pose_variance: float = 0.0
    closest_view_distance: float = math.inf
    farthest_valid_view_distance: float = 0.0
    head_pan: set[float] = field(default_factory=set)
    head_tilt: set[float] = field(default_factory=set)
    evidence_pngs: set[str] = field(default_factory=set)
    failure_reason: str = "NOT_OBSERVED"


class ArucoCoverageMatrix:
    """Coverage is derived only from recorded detector frames, never assignments."""

    FIELDNAMES = (
        "aruco_id", "shelf", "layer", "column", "observed",
        "observation_pose_count", "observation_poses", "frame_count", "stable_frame_count",
        "min_pixel_edge", "max_pose_variance", "closest_view_distance",
        "farthest_valid_view_distance", "head_pan", "head_tilt",
        "evidence_png_count", "validated", "failure_reason",
    )

    def __init__(self, *, minimum_stable_frames: int = 3) -> None:
        if type(minimum_stable_frames) is not int or minimum_stable_frames < 1:
            raise ValueError("minimum_stable_frames must be a positive integer")
        self.minimum_stable_frames = minimum_stable_frames
        self._entries = {marker_id: _CoverageEntry() for marker_id in range(45)}

    def record(self, observation: MarkerCoverageObservation) -> None:
        if not isinstance(observation, MarkerCoverageObservation):
            raise TypeError("coverage accepts MarkerCoverageObservation only")
        entry = self._entries[observation.aruco_id]
        entry.observation_poses.add(observation.observation_pose)
        entry.frame_count += 1
        entry.min_pixel_edge = min(entry.min_pixel_edge, observation.pixel_edge)
        entry.head_pan.add(round(observation.head_pan, 6))
        entry.head_tilt.add(round(observation.head_tilt, 6))
        if observation.stable:
            entry.stable_frame_count += 1
            entry.max_pose_variance = max(entry.max_pose_variance, observation.pose_variance)
            entry.closest_view_distance = min(entry.closest_view_distance, observation.view_distance)
            entry.farthest_valid_view_distance = max(entry.farthest_valid_view_distance, observation.view_distance)
        if observation.evidence_png:
            entry.evidence_pngs.add(observation.evidence_png)
        entry.failure_reason = ""

    def set_failure_reason(self, aruco_id: int, reason: str) -> None:
        if type(aruco_id) is not int or aruco_id not in range(45) or not reason.strip():
            raise ValueError("failure reason requires a valid ArUco ID and reason")
        if self._entries[aruco_id].frame_count == 0:
            self._entries[aruco_id].failure_reason = reason

    def rows(self) -> tuple[dict[str, object], ...]:
        rows = []
        for marker_id in range(45):
            slot, entry = aruco_id_to_slot(marker_id), self._entries[marker_id]
            observed = entry.frame_count > 0
            validated = entry.stable_frame_count >= self.minimum_stable_frames and bool(entry.evidence_pngs)
            rows.append({
                "aruco_id": marker_id,
                "shelf": slot.shelf,
                "layer": slot.layer,
                "column": slot.column,
                "observed": observed,
                "observation_pose_count": len(entry.observation_poses),
                "observation_poses": "|".join(sorted(entry.observation_poses)),
                "frame_count": entry.frame_count,
                "stable_frame_count": entry.stable_frame_count,
                "min_pixel_edge": "" if not observed else entry.min_pixel_edge,
                "max_pose_variance": "" if not entry.stable_frame_count else entry.max_pose_variance,
                "closest_view_distance": "" if not entry.stable_frame_count else entry.closest_view_distance,
                "farthest_valid_view_distance": "" if not entry.stable_frame_count else entry.farthest_valid_view_distance,
                "head_pan": "|".join(map(str, sorted(entry.head_pan))),
                "head_tilt": "|".join(map(str, sorted(entry.head_tilt))),
                "evidence_png_count": len(entry.evidence_pngs),
                "validated": validated,
                "failure_reason": "" if validated else (entry.failure_reason or "INSUFFICIENT_STABLE_EVIDENCE"),
            })
        return tuple(rows)

    def observed_ids(self) -> tuple[int, ...]:
        return tuple(row["aruco_id"] for row in self.rows() if row["observed"])

    def validated_ids(self) -> tuple[int, ...]:
        return tuple(row["aruco_id"] for row in self.rows() if row["validated"])

    def write_csv(self, path: str | Path) -> None:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        with destination.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=self.FIELDNAMES)
            writer.writeheader()
            writer.writerows(self.rows())

    def merge_csv(self, path: str | Path, *, fallback_observation_pose: str) -> None:
        """Merge an earlier real scan without turning absent rows into observations."""

        source = Path(path)
        with source.open(newline="", encoding="utf-8") as stream:
            rows = tuple(csv.DictReader(stream))
        if len(rows) != 45:
            raise ValueError("coverage CSV must contain all 45 honest rows")
        for row in rows:
            if row["observed"].lower() != "true":
                continue
            marker_id = int(row["aruco_id"])
            entry = self._entries[marker_id]
            poses = row.get("observation_poses", "") or fallback_observation_pose
            entry.observation_poses.update(value for value in poses.split("|") if value)
            entry.frame_count += int(row["frame_count"])
            entry.stable_frame_count += int(row["stable_frame_count"])
            entry.min_pixel_edge = min(entry.min_pixel_edge, float(row["min_pixel_edge"]))
            if row["max_pose_variance"]:
                entry.max_pose_variance = max(entry.max_pose_variance, float(row["max_pose_variance"]))
            if row["closest_view_distance"]:
                entry.closest_view_distance = min(entry.closest_view_distance, float(row["closest_view_distance"]))
            if row["farthest_valid_view_distance"]:
                entry.farthest_valid_view_distance = max(entry.farthest_valid_view_distance, float(row["farthest_valid_view_distance"]))
            entry.head_pan.update(float(value) for value in row["head_pan"].split("|") if value)
            entry.head_tilt.update(float(value) for value in row["head_tilt"].split("|") if value)
            for index in range(int(row["evidence_png_count"])):
                entry.evidence_pngs.add(f"{source}:{marker_id}:{index}")
            entry.failure_reason = ""


class HeadScanSafetyGate:
    """Allow a head command only while desired, actual, and odometry base motion are zero."""

    def __init__(self, *, linear_tolerance: float = 0.005, angular_tolerance: float = 0.01) -> None:
        self.linear_tolerance = linear_tolerance
        self.angular_tolerance = angular_tolerance

    def permits(self, *, desired_linear: float, desired_angular: float, actual_linear: float, actual_angular: float, odom_linear: float, odom_angular: float) -> bool:
        values = (desired_linear, desired_angular, actual_linear, actual_angular, odom_linear, odom_angular)
        if any(not math.isfinite(value) for value in values):
            return False
        return (
            abs(desired_linear) <= self.linear_tolerance
            and abs(actual_linear) <= self.linear_tolerance
            and abs(odom_linear) <= self.linear_tolerance
            and abs(desired_angular) <= self.angular_tolerance
            and abs(actual_angular) <= self.angular_tolerance
            and abs(odom_angular) <= self.angular_tolerance
        )
