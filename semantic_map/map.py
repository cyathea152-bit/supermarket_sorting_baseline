"""Distance- and class-based object association without fixed coordinates."""

from __future__ import annotations

import math
from dataclasses import dataclass

from core.perception import Detection, MarkerObservation, ObjectPose
from semantic_map.object_instance import ObjectInstance, ObjectStatus


@dataclass(frozen=True)
class SemanticMapUpdate:
    success: bool
    instance: ObjectInstance | None
    created: bool
    reason: str

    def __post_init__(self) -> None:
        if self.success != (self.instance is not None):
            raise ValueError("successful map updates must contain an instance")
        if not self.reason:
            raise ValueError("map update reason cannot be empty")


class SemanticMap:
    """Track multiple product instances and independent marker observations."""

    def __init__(self, association_distance_m: float = 0.35) -> None:
        if not math.isfinite(association_distance_m) or association_distance_m <= 0.0:
            raise ValueError("association_distance_m must be finite and positive")
        self.association_distance_m = association_distance_m
        self._instances: dict[str, ObjectInstance] = {}
        self._markers: dict[int, MarkerObservation] = {}
        self._next_instance_number = 1

    @property
    def instances(self) -> tuple[ObjectInstance, ...]:
        return tuple(self._instances.values())

    @property
    def markers(self) -> tuple[MarkerObservation, ...]:
        return tuple(self._markers.values())

    def update_detection(self, detection: Detection) -> SemanticMapUpdate:
        if not isinstance(detection, Detection):
            raise TypeError("detection must be a Detection")
        if detection.position_3d is None:
            return SemanticMapUpdate(False, None, False, "POSITION_UNAVAILABLE")
        pose = detection.position_3d
        match = self._nearest_match(detection.class_name, pose)
        if match is None:
            instance = ObjectInstance(
                instance_id=self._allocate_instance_id(detection.class_name),
                class_name=detection.class_name,
                pose=pose,
                confidence=min(detection.confidence, pose.confidence),
                last_seen=detection.timestamp,
                status=ObjectStatus.VISIBLE,
            )
            self._instances[instance.instance_id] = instance
            return SemanticMapUpdate(True, instance, True, "CREATED")
        match.pose = pose
        match.confidence = min(detection.confidence, pose.confidence)
        match.last_seen = detection.timestamp
        match.status = ObjectStatus.VISIBLE
        return SemanticMapUpdate(True, match, False, "UPDATED")

    def add_instance(self, instance: ObjectInstance) -> None:
        if not isinstance(instance, ObjectInstance):
            raise TypeError("instance must be an ObjectInstance")
        if instance.instance_id in self._instances:
            raise ValueError(f"duplicate instance id: {instance.instance_id}")
        self._instances[instance.instance_id] = instance

    def update_marker(self, observation: MarkerObservation) -> None:
        if not isinstance(observation, MarkerObservation):
            raise TypeError("observation must be a MarkerObservation")
        previous = self._markers.get(observation.marker_id)
        if previous is None or observation.timestamp >= previous.timestamp:
            self._markers[observation.marker_id] = observation

    def mark_lost(self, now: float, timeout_sec: float) -> tuple[ObjectInstance, ...]:
        if not math.isfinite(now) or now < 0.0:
            raise ValueError("now must be finite and non-negative")
        if not math.isfinite(timeout_sec) or timeout_sec <= 0.0:
            raise ValueError("timeout_sec must be finite and positive")
        changed: list[ObjectInstance] = []
        for instance in self._instances.values():
            if (
                instance.status is ObjectStatus.VISIBLE
                and now - instance.last_seen > timeout_sec
            ):
                instance.status = ObjectStatus.LOST
                changed.append(instance)
        return tuple(changed)

    def mark_picked(self, instance_id: str) -> ObjectInstance:
        instance = self.get_instance(instance_id)
        instance.status = ObjectStatus.PICKED
        return instance

    def get_instance(self, instance_id: str) -> ObjectInstance:
        try:
            return self._instances[instance_id]
        except KeyError as exc:
            raise KeyError(f"unknown instance: {instance_id}") from exc

    def query_object(
        self,
        class_name: str,
        *,
        include_lost: bool = True,
    ) -> tuple[ObjectInstance, ...]:
        if not isinstance(class_name, str) or not class_name.strip():
            raise ValueError("class_name must be a non-empty string")
        allowed = {
            ObjectStatus.UNKNOWN,
            ObjectStatus.VISIBLE,
            ObjectStatus.SLOT_CONFIRMED,
            ObjectStatus.GRASPABLE,
            ObjectStatus.RESERVED,
        }
        if include_lost:
            allowed.add(ObjectStatus.LOST)
        matches = [
            instance
            for instance in self._instances.values()
            if instance.class_name == class_name and instance.status in allowed
        ]
        return tuple(
            sorted(
                matches,
                key=lambda item: (
                    item.status is not ObjectStatus.VISIBLE,
                    -item.confidence,
                    -item.last_seen,
                    item.instance_id,
                ),
            )
        )

    def _nearest_match(self, class_name: str, pose: ObjectPose) -> ObjectInstance | None:
        candidates: list[tuple[float, ObjectInstance]] = []
        for instance in self._instances.values():
            if instance.class_name != class_name or instance.status is ObjectStatus.PICKED:
                continue
            if instance.pose.frame_id != pose.frame_id:
                continue
            distance = math.sqrt(
                (instance.pose.x - pose.x) ** 2
                + (instance.pose.y - pose.y) ** 2
                + (instance.pose.z - pose.z) ** 2
            )
            if distance <= self.association_distance_m:
                candidates.append((distance, instance))
        return min(candidates, key=lambda item: item[0])[1] if candidates else None

    def _allocate_instance_id(self, class_name: str) -> str:
        while True:
            candidate = f"{class_name}-{self._next_instance_number:04d}"
            self._next_instance_number += 1
            if candidate not in self._instances:
                return candidate
