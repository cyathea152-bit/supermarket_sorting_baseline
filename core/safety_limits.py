"""Pure-Python velocity supervision, TTL, and SAFE_STOP semantics."""

from __future__ import annotations

import math
from dataclasses import dataclass

from core.safety_reasons import SafetyReason, SafetyReasonRegistry
from core.state_machine import MachineState, StateMachine


@dataclass(frozen=True)
class SafetyConfig:
    command_publish_hz: float = 50.0
    command_ttl_sec: float = 0.25
    max_linear_velocity: float = 0.45
    max_angular_velocity: float = 1.2
    max_linear_acceleration: float = 0.8
    max_angular_acceleration: float = 5.0
    zero_publish_count_on_shutdown: int = 5

    def __post_init__(self):
        numeric = (
            self.command_publish_hz,
            self.command_ttl_sec,
            self.max_linear_velocity,
            self.max_angular_velocity,
            self.max_linear_acceleration,
            self.max_angular_acceleration,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in numeric):
            raise ValueError("all safety limits must be finite and positive")
        if type(self.zero_publish_count_on_shutdown) is not int:
            raise ValueError("zero_publish_count_on_shutdown must be an integer")
        if self.zero_publish_count_on_shutdown < 1:
            raise ValueError("zero_publish_count_on_shutdown must be at least 1")


@dataclass(frozen=True)
class VelocityCommand:
    linear_x: float = 0.0
    angular_z: float = 0.0

    @property
    def is_zero(self) -> bool:
        return self.linear_x == 0.0 and self.angular_z == 0.0


@dataclass(frozen=True)
class VelocityOverride:
    """Directional and distance-based constraints applied before publication."""

    linear_scale: float = 1.0
    block_forward: bool = False
    block_reverse: bool = False
    block_turn_left: bool = False
    block_turn_right: bool = False

    def __post_init__(self):
        if not math.isfinite(self.linear_scale) or not 0.0 <= self.linear_scale <= 1.0:
            raise ValueError("linear_scale must be finite and in [0, 1]")


@dataclass(frozen=True)
class SafetyOutput:
    command: VelocityCommand
    command_age: float | None
    safety_state: MachineState
    stop_reason: str
    clamp_reason: tuple[str, ...]
    command_sequence: int


def _toward(current: float, target: float, maximum_delta: float) -> float:
    delta = target - current
    if delta > maximum_delta:
        return current + maximum_delta
    if delta < -maximum_delta:
        return current - maximum_delta
    return target


class BaseCommandSafety:
    """Stateful command filter designed to be ticked by an independent node."""

    def __init__(self, config: SafetyConfig | None = None):
        self.config = config or SafetyConfig()
        self.state_machine = StateMachine()
        self._desired: VelocityCommand | None = None
        self._desired_stamp: float | None = None
        self._current = VelocityCommand()
        self._last_tick: float | None = None
        self._clamp_reason: tuple[str, ...] = ()
        self._stop_reason = "no_command"
        self._external_stop_reason: str | None = None
        self.reason_registry = SafetyReasonRegistry()
        self._velocity_override = VelocityOverride()
        self._sequence = 0

    @property
    def current_command(self) -> VelocityCommand:
        return self._current

    def receive_desired(
        self,
        linear_x: float,
        angular_z: float,
        stamp: float,
        now: float | None = None,
    ) -> bool:
        values = (linear_x, angular_z, stamp)
        if any(not math.isfinite(float(value)) for value in values):
            self._desired = None
            self._desired_stamp = None
            self._current = VelocityCommand()
            self._stop_reason = "invalid_command"
            self._enter_recoverable("invalid_command", now)
            return False

        command = VelocityCommand(float(linear_x), float(angular_z))
        if (
            self.state_machine.state is MachineState.LATCHED_STOP
            and not command.is_zero
        ):
            self._stop_reason = "latched_stop"
            return False

        reasons: list[str] = []
        clamped_linear = max(
            -self.config.max_linear_velocity,
            min(self.config.max_linear_velocity, command.linear_x),
        )
        clamped_angular = max(
            -self.config.max_angular_velocity,
            min(self.config.max_angular_velocity, command.angular_z),
        )
        if clamped_linear != command.linear_x:
            reasons.append("linear_velocity_clamped")
        if clamped_angular != command.angular_z:
            reasons.append("angular_velocity_clamped")
        self._desired = VelocityCommand(clamped_linear, clamped_angular)
        self._desired_stamp = float(stamp)
        self._clamp_reason = tuple(reasons)
        self._stop_reason = ""
        self.reason_registry.clear(SafetyReason.COMMAND_TIMEOUT, now or stamp)
        if self.reason_registry.active_reason is None:
            self._enter_running(now)
        return True

    def tick(self, now: float) -> SafetyOutput:
        now = float(now)
        self._sequence += 1
        dt = (
            1.0 / self.config.command_publish_hz
            if self._last_tick is None
            else max(0.0, now - self._last_tick)
        )
        self._last_tick = now

        if self.state_machine.state is MachineState.LATCHED_STOP:
            return self._immediate_zero(None, "latched_stop")
        active_reason = self.reason_registry.active_reason
        if active_reason is not None:
            display_reason = self._display_reason(active_reason.reason)
            self._stop_reason = display_reason
            self._enter_recoverable(display_reason, now)
            return self._immediate_zero(None, display_reason)
        if self._desired is None or self._desired_stamp is None:
            self._enter_recoverable(self._stop_reason or "no_command", now)
            return self._immediate_zero(None, self._stop_reason or "no_command")

        age = max(0.0, now - self._desired_stamp)
        if age > self.config.command_ttl_sec:
            self._stop_reason = "command_timeout"
            self.reason_registry.activate(
                SafetyReason.COMMAND_TIMEOUT,
                now,
                source="desired_command",
                clear_condition="fresh_desired_command",
            )
            self._enter_recoverable(self._stop_reason, now)
            return self._immediate_zero(age, self._stop_reason)

        self._enter_running(now)
        target = self._desired
        tick_clamp_reasons = list(self._clamp_reason)
        override = self._velocity_override
        if target is None:  # guarded above; keeps type checkers honest
            return self._immediate_zero(age, "no_command")
        if target.linear_x > 0.0 and override.block_forward:
            return self._immediate_zero(age, "FRONT_OBSTACLE_EMERGENCY")
        if target.linear_x < 0.0 and override.block_reverse:
            return self._immediate_zero(age, "REAR_OBSTACLE")
        adjusted_linear = target.linear_x
        adjusted_angular = target.angular_z
        if adjusted_linear > 0.0 and override.linear_scale < 1.0:
            adjusted_linear *= override.linear_scale
            tick_clamp_reasons.append("scan_distance_slowdown")
        if adjusted_angular > 0.0 and override.block_turn_left:
            adjusted_angular = 0.0
            tick_clamp_reasons.append("left_turn_blocked")
        if adjusted_angular < 0.0 and override.block_turn_right:
            adjusted_angular = 0.0
            tick_clamp_reasons.append("right_turn_blocked")
        self._current = VelocityCommand(
            _toward(
                self._current.linear_x,
                adjusted_linear,
                self.config.max_linear_acceleration * dt,
            ),
            _toward(
                self._current.angular_z,
                adjusted_angular,
                self.config.max_angular_acceleration * dt,
            ),
        )
        self._clamp_reason = tuple(dict.fromkeys(tick_clamp_reasons))
        return self._output(age, "")

    def set_velocity_override(self, override: VelocityOverride) -> None:
        if not isinstance(override, VelocityOverride):
            raise TypeError("override must be a VelocityOverride")
        self._velocity_override = override

    def set_external_stop(self, reason: str, now: float | None = None) -> None:
        self._external_stop_reason = self._validated_reason(reason)
        self._current = VelocityCommand()
        self._stop_reason = self._external_stop_reason
        self.reason_registry.activate(
            self._external_stop_reason,
            0.0 if now is None else now,
            source="external",
            clear_condition="clear_recoverable_stop",
        )
        self._enter_recoverable(self._stop_reason, now)

    def clear_recoverable_stop(self, now: float | None = None) -> None:
        timestamp = 0.0 if now is None else now
        if self._external_stop_reason is not None:
            self.reason_registry.clear(self._external_stop_reason, timestamp)
        self._external_stop_reason = None
        self._desired = None
        self._desired_stamp = None
        self._stop_reason = "no_command"
        if (
            self.reason_registry.active_reason is None
            and self.state_machine.state is MachineState.RECOVERABLE_STOP
        ):
            self.state_machine.transition(
                MachineState.READY, "recoverable external stop cleared", now
            )

    def set_sensor_stop(
        self,
        reason: str | SafetyReason,
        now: float,
        *,
        source: str = "sensor",
        clear_condition: str = "sensor_recovery",
    ) -> None:
        self.reason_registry.activate(
            reason,
            now,
            source=source,
            clear_condition=clear_condition,
        )

    def clear_sensor_stop(self, reason: str | SafetyReason, now: float) -> None:
        self.reason_registry.clear(reason, now)

    def latch_danger_stop(self, reason: str, now: float | None = None) -> None:
        reason = self._validated_reason(reason)
        self._external_stop_reason = None
        self._current = VelocityCommand()
        self._stop_reason = reason
        self.reason_registry.activate(
            SafetyReason.DANGER_LATCHED,
            0.0 if now is None else now,
            source="danger_latch",
            clear_condition="explicit_reset_latched_stop",
        )
        if self.state_machine.state is not MachineState.LATCHED_STOP:
            self.state_machine.transition(MachineState.LATCHED_STOP, reason, now)

    def reset_latched_stop(self, now: float | None = None) -> None:
        self.state_machine.reset_latched_stop(
            "explicit latched stop reset",
            velocity_is_zero=self._current.is_zero,
            timestamp=now,
        )
        self._desired = None
        self._desired_stamp = None
        self.reason_registry.clear(SafetyReason.DANGER_LATCHED, 0.0 if now is None else now)
        self._stop_reason = "no_command"

    def _enter_running(self, now: float | None) -> None:
        state = self.state_machine.state
        if state is MachineState.IDLE:
            self.state_machine.transition(MachineState.READY, "first valid command", now)
            state = self.state_machine.state
        if state in {MachineState.READY, MachineState.RECOVERABLE_STOP}:
            self.state_machine.transition(MachineState.RUNNING, "valid command", now)

    def _enter_recoverable(self, reason: str, now: float | None) -> None:
        state = self.state_machine.state
        if state not in {MachineState.RECOVERABLE_STOP, MachineState.LATCHED_STOP}:
            self.state_machine.transition(MachineState.RECOVERABLE_STOP, reason, now)

    @staticmethod
    def _validated_reason(reason: str) -> str:
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError("stop reason must be non-empty")
        return reason

    @staticmethod
    def _display_reason(reason: str) -> str:
        # Preserve the M1 public trace spelling while new sensor reasons use
        # the explicit uppercase registry names.
        if reason == SafetyReason.COMMAND_TIMEOUT.value:
            return "command_timeout"
        return reason

    def _immediate_zero(self, age: float | None, reason: str) -> SafetyOutput:
        self._current = VelocityCommand()
        return self._output(age, reason)

    def _output(self, age: float | None, reason: str) -> SafetyOutput:
        return SafetyOutput(
            command=self._current,
            command_age=age,
            safety_state=self.state_machine.state,
            stop_reason=reason,
            clamp_reason=self._clamp_reason,
            command_sequence=self._sequence,
        )
