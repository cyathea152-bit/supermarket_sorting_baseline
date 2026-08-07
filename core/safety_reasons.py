"""Deterministic safety-stop reason registry with explicit priorities."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class SafetyReason(str, Enum):
    COMMAND_TIMEOUT = "COMMAND_TIMEOUT"
    SCAN_STALE = "SCAN_STALE"
    SCAN_INVALID = "SCAN_INVALID"
    FRONT_OBSTACLE_EMERGENCY = "FRONT_OBSTACLE_EMERGENCY"
    SIDE_OBSTACLE = "SIDE_OBSTACLE"
    REAR_OBSTACLE = "REAR_OBSTACLE"
    ODOM_STALE = "ODOM_STALE"
    TF_UNAVAILABLE = "TF_UNAVAILABLE"
    PATH_BLOCKED = "PATH_BLOCKED"
    NO_PROGRESS = "NO_PROGRESS"
    EXTERNAL_RECOVERABLE_STOP = "EXTERNAL_RECOVERABLE_STOP"
    MANIPULATION_LOCK = "MANIPULATION_LOCK"
    DANGER_LATCHED = "DANGER_LATCHED"


REASON_PRIORITY: dict[str, int] = {
    SafetyReason.DANGER_LATCHED.value: 1000,
    SafetyReason.FRONT_OBSTACLE_EMERGENCY.value: 900,
    SafetyReason.REAR_OBSTACLE.value: 890,
    SafetyReason.SCAN_INVALID.value: 800,
    SafetyReason.SCAN_STALE.value: 790,
    SafetyReason.ODOM_STALE.value: 780,
    SafetyReason.TF_UNAVAILABLE.value: 770,
    SafetyReason.SIDE_OBSTACLE.value: 700,
    SafetyReason.EXTERNAL_RECOVERABLE_STOP.value: 600,
    SafetyReason.MANIPULATION_LOCK.value: 650,
    SafetyReason.PATH_BLOCKED.value: 500,
    SafetyReason.NO_PROGRESS.value: 490,
    SafetyReason.COMMAND_TIMEOUT.value: 100,
}


@dataclass
class SafetyReasonRecord:
    reason: str
    source: str
    first_seen_time: float
    last_seen_time: float
    active: bool
    clear_condition: str
    priority: int


class SafetyReasonRegistry:
    """Track independent stop causes without losing still-active causes."""

    def __init__(self):
        self._records: dict[str, SafetyReasonRecord] = {}

    def activate(
        self,
        reason: str | SafetyReason,
        now: float,
        *,
        source: str = "unknown",
        clear_condition: str = "explicit_clear",
    ) -> SafetyReasonRecord:
        key = reason.value if isinstance(reason, SafetyReason) else str(reason)
        timestamp = float(now)
        record = self._records.get(key)
        if record is None:
            record = SafetyReasonRecord(
                reason=key,
                source=source,
                first_seen_time=timestamp,
                last_seen_time=timestamp,
                active=True,
                clear_condition=clear_condition,
                priority=REASON_PRIORITY.get(key, 1),
            )
            self._records[key] = record
        else:
            record.last_seen_time = timestamp
            record.active = True
            record.source = source
            record.clear_condition = clear_condition
        return record

    def clear(self, reason: str | SafetyReason, now: float) -> bool:
        key = reason.value if isinstance(reason, SafetyReason) else str(reason)
        record = self._records.get(key)
        if record is None:
            return False
        record.last_seen_time = float(now)
        record.active = False
        return True

    def is_active(self, reason: str | SafetyReason) -> bool:
        key = reason.value if isinstance(reason, SafetyReason) else str(reason)
        return bool(self._records.get(key) and self._records[key].active)

    @property
    def active_records(self) -> tuple[SafetyReasonRecord, ...]:
        return tuple(
            sorted(
                (record for record in self._records.values() if record.active),
                key=lambda record: (-record.priority, record.reason),
            )
        )

    @property
    def active_reason(self) -> SafetyReasonRecord | None:
        records = self.active_records
        return records[0] if records else None

    @property
    def records(self) -> tuple[SafetyReasonRecord, ...]:
        return tuple(self._records.values())
