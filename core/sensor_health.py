"""Monotonic-clock health tracking for low-rate robot sensors."""

from __future__ import annotations

import math
from dataclasses import dataclass

from core.safety_reasons import SafetyReason


@dataclass(frozen=True)
class SensorHealthConfig:
    scan_timeout_sec: float = 1.1
    scan_recovery_frames: int = 3
    odom_timeout_sec: float = 0.30
    tf_timeout_sec: float = 0.30
    sensor_startup_grace_sec: float = 2.0

    def __post_init__(self):
        values = (
            self.scan_timeout_sec,
            self.odom_timeout_sec,
            self.tf_timeout_sec,
        )
        if any(not math.isfinite(value) or value <= 0 for value in values):
            raise ValueError("sensor TTL values must be finite and positive")
        if type(self.scan_recovery_frames) is not int or self.scan_recovery_frames < 1:
            raise ValueError("scan_recovery_frames must be a positive integer")
        if (
            not math.isfinite(self.sensor_startup_grace_sec)
            or self.sensor_startup_grace_sec < 0
        ):
            raise ValueError("sensor_startup_grace_sec must be finite and non-negative")


@dataclass(frozen=True)
class SensorHealthSnapshot:
    now: float
    last_scan_time: float | None
    last_odom_time: float | None
    last_tf_success_time: float | None
    scan_valid: bool
    odom_valid: bool
    tf_valid: bool
    scan_recovery_count: int
    scan_ready: bool
    reasons: tuple[str, ...]

    @property
    def ready(self) -> bool:
        return self.scan_ready and self.odom_valid and self.tf_valid


class SensorHealthMonitor:
    """Track freshness and require multiple consecutive valid Scan frames."""

    def __init__(self, config: SensorHealthConfig | None = None, start_time: float = 0.0):
        self.config = config or SensorHealthConfig()
        self.start_time = float(start_time)
        self.last_scan_time: float | None = None
        self.last_odom_time: float | None = None
        self.last_tf_success_time: float | None = None
        self.scan_valid = False
        self.odom_valid = False
        self.tf_valid = False
        self.scan_recovery_count = 0

    def mark_scan(self, now: float, valid: bool) -> None:
        now = float(now)
        self.last_scan_time = now
        self.scan_valid = bool(valid)
        if valid:
            self.scan_recovery_count += 1
        else:
            self.scan_recovery_count = 0

    def mark_odom(self, now: float, valid: bool = True) -> None:
        self.last_odom_time = float(now)
        self.odom_valid = bool(valid)

    def mark_tf(self, now: float, valid: bool = True) -> None:
        if valid:
            self.last_tf_success_time = float(now)
        self.tf_valid = bool(valid)

    def snapshot(self, now: float) -> SensorHealthSnapshot:
        now = float(now)
        in_grace = now - self.start_time < self.config.sensor_startup_grace_sec
        scan_age = (
            math.inf if self.last_scan_time is None else max(0.0, now - self.last_scan_time)
        )
        odom_age = (
            math.inf if self.last_odom_time is None else max(0.0, now - self.last_odom_time)
        )
        tf_age = (
            math.inf
            if self.last_tf_success_time is None
            else max(0.0, now - self.last_tf_success_time)
        )
        scan_ready = (
            self.scan_valid
            and self.scan_recovery_count >= self.config.scan_recovery_frames
            and scan_age <= self.config.scan_timeout_sec
        )
        reasons: list[str] = []
        if not in_grace:
            if self.last_scan_time is None or scan_age > self.config.scan_timeout_sec:
                reasons.append(SafetyReason.SCAN_STALE.value)
            elif not self.scan_valid or not scan_ready:
                reasons.append(SafetyReason.SCAN_INVALID.value)
            if self.last_odom_time is None or not self.odom_valid or odom_age > self.config.odom_timeout_sec:
                reasons.append(SafetyReason.ODOM_STALE.value)
            if self.last_tf_success_time is None or not self.tf_valid or tf_age > self.config.tf_timeout_sec:
                reasons.append(SafetyReason.TF_UNAVAILABLE.value)
        return SensorHealthSnapshot(
            now=now,
            last_scan_time=self.last_scan_time,
            last_odom_time=self.last_odom_time,
            last_tf_success_time=self.last_tf_success_time,
            scan_valid=self.scan_valid,
            odom_valid=self.odom_valid,
            tf_valid=self.tf_valid,
            scan_recovery_count=self.scan_recovery_count,
            scan_ready=scan_ready,
            reasons=tuple(reasons),
        )

