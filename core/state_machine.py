"""Minimal explicit state machine shared by safety-facing components."""

from __future__ import annotations

import time
from dataclasses import dataclass
from enum import Enum


class StateTransitionError(RuntimeError):
    """Raised when a state transition is not permitted."""


class MachineState(str, Enum):
    IDLE = "IDLE"
    READY = "READY"
    RUNNING = "RUNNING"
    RECOVERABLE_STOP = "RECOVERABLE_STOP"
    LATCHED_STOP = "LATCHED_STOP"
    FINISHED = "FINISHED"


@dataclass(frozen=True)
class StateChange:
    previous: MachineState
    current: MachineState
    reason: str
    timestamp: float


_ALLOWED = {
    MachineState.IDLE: {
        MachineState.READY,
        MachineState.RECOVERABLE_STOP,
        MachineState.LATCHED_STOP,
        MachineState.FINISHED,
    },
    MachineState.READY: {
        MachineState.RUNNING,
        MachineState.RECOVERABLE_STOP,
        MachineState.LATCHED_STOP,
        MachineState.FINISHED,
    },
    MachineState.RUNNING: {
        MachineState.READY,
        MachineState.RECOVERABLE_STOP,
        MachineState.LATCHED_STOP,
        MachineState.FINISHED,
    },
    MachineState.RECOVERABLE_STOP: {
        MachineState.READY,
        MachineState.RUNNING,
        MachineState.LATCHED_STOP,
        MachineState.FINISHED,
    },
    MachineState.LATCHED_STOP: set(),
    MachineState.FINISHED: set(),
}


class StateMachine:
    def __init__(self, initial: MachineState = MachineState.IDLE):
        self._state = MachineState(initial)
        self._history: list[StateChange] = []

    @property
    def state(self) -> MachineState:
        return self._state

    @property
    def history(self) -> tuple[StateChange, ...]:
        return tuple(self._history)

    @property
    def last_change(self) -> StateChange | None:
        return self._history[-1] if self._history else None

    def transition(
        self,
        target: MachineState,
        reason: str,
        timestamp: float | None = None,
    ) -> StateChange:
        target = MachineState(target)
        if target == self._state:
            raise StateTransitionError(f"state is already {target.value}")
        if target not in _ALLOWED[self._state]:
            raise StateTransitionError(
                f"illegal transition {self._state.value} -> {target.value}: {reason}"
            )
        return self._record(target, reason, timestamp)

    def reset_latched_stop(
        self,
        reason: str,
        velocity_is_zero: bool,
        timestamp: float | None = None,
    ) -> StateChange:
        if self._state is not MachineState.LATCHED_STOP:
            raise StateTransitionError("reset is only valid in LATCHED_STOP")
        if not velocity_is_zero:
            raise StateTransitionError("latched stop reset requires zero velocity")
        return self._record(MachineState.READY, reason, timestamp)

    def _record(
        self,
        target: MachineState,
        reason: str,
        timestamp: float | None,
    ) -> StateChange:
        if not isinstance(reason, str) or not reason.strip():
            raise StateTransitionError("state transition reason must be non-empty")
        changed_at = time.monotonic() if timestamp is None else float(timestamp)
        change = StateChange(self._state, target, reason, changed_at)
        self._state = target
        self._history.append(change)
        return change

