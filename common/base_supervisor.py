"""Pure final-stage base command supervision for the V3 R1.5 controller."""

from dataclasses import dataclass

import numpy as np

from common.r15_approach import LaserSafetyGate


@dataclass(frozen=True)
class SupervisorConfig:
    publish_hz: float = 50.0
    command_ttl_s: float = 0.25
    max_linear_mps: float = 0.45
    max_angular_rps: float = 1.20
    max_linear_acc_mps2: float = 0.80
    max_angular_acc_rps2: float = 5.0

    def __post_init__(self):
        values = np.asarray(tuple(self.__dict__.values()), dtype=float)
        if not np.all(np.isfinite(values)) or np.any(values <= 0.0):
            raise ValueError("supervisor limits must be finite and positive")


@dataclass(frozen=True)
class SupervisedCommand:
    linear_x: float
    angular_z: float
    status: str


class BaseVelocitySupervisor:
    """Own desired-command TTL, LaserScan gating, and final acceleration state."""

    def __init__(self, config=None, laser_gate=None):
        self.config = config or SupervisorConfig()
        self.laser_gate = laser_gate or LaserSafetyGate()
        self.desired_linear = 0.0
        self.desired_angular = 0.0
        self.desired_stamp = None
        self.current_linear = 0.0
        self.current_angular = 0.0

    def receive_desired(self, *, linear: float, angular: float, stamp: float) -> bool:
        values = np.asarray((linear, angular, stamp), dtype=float)
        if not np.all(np.isfinite(values)):
            self.force_zero()
            self.desired_stamp = None
            return False
        self.desired_linear = float(
            np.clip(linear, -self.config.max_linear_mps, self.config.max_linear_mps)
        )
        self.desired_angular = float(
            np.clip(
                angular,
                -self.config.max_angular_rps,
                self.config.max_angular_rps,
            )
        )
        self.desired_stamp = float(stamp)
        return True

    def force_zero(self):
        self.desired_linear = self.desired_angular = 0.0
        self.current_linear = self.current_angular = 0.0

    def tick(self, *, now: float) -> SupervisedCommand:
        if (
            self.desired_stamp is None
            or not np.isfinite(now)
            or now < self.desired_stamp
            or now - self.desired_stamp > self.config.command_ttl_s
        ):
            self.force_zero()
            return SupervisedCommand(0.0, 0.0, "COMMAND_TIMEOUT")
        if self.desired_linear == 0.0 and self.desired_angular == 0.0:
            self.force_zero()
            return SupervisedCommand(0.0, 0.0, "COMMAND_ZERO")

        safe_linear, safe_angular, status = self.laser_gate.filter(
            now=now,
            linear=self.desired_linear,
            angular=self.desired_angular,
        )
        if safe_linear == 0.0 and safe_angular == 0.0:
            self.force_zero()
            return SupervisedCommand(0.0, 0.0, status)

        dt = 1.0 / self.config.publish_hz
        self.current_linear += float(
            np.clip(
                safe_linear - self.current_linear,
                -self.config.max_linear_acc_mps2 * dt,
                self.config.max_linear_acc_mps2 * dt,
            )
        )
        self.current_angular += float(
            np.clip(
                safe_angular - self.current_angular,
                -self.config.max_angular_acc_rps2 * dt,
                self.config.max_angular_acc_rps2 * dt,
            )
        )
        return SupervisedCommand(
            self.current_linear,
            self.current_angular,
            status,
        )
