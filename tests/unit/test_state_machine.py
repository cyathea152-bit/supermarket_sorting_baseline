import pytest

from core.state_machine import MachineState, StateMachine, StateTransitionError


def test_valid_state_transitions():
    machine = StateMachine()
    machine.transition(MachineState.READY, "configured", 1.0)
    machine.transition(MachineState.RUNNING, "command received", 2.0)
    machine.transition(MachineState.FINISHED, "task complete", 3.0)
    assert machine.state is MachineState.FINISHED
    assert [change.timestamp for change in machine.history] == [1.0, 2.0, 3.0]


def test_illegal_state_transition_is_rejected():
    machine = StateMachine()
    with pytest.raises(StateTransitionError, match="illegal transition"):
        machine.transition(MachineState.RUNNING, "skipped ready")


def test_recoverable_stop_can_resume():
    machine = StateMachine(MachineState.RUNNING)
    machine.transition(MachineState.RECOVERABLE_STOP, "timeout")
    machine.transition(MachineState.RUNNING, "fresh command")
    assert machine.state is MachineState.RUNNING


def test_latched_stop_cannot_auto_resume():
    machine = StateMachine(MachineState.RUNNING)
    machine.transition(MachineState.LATCHED_STOP, "danger")
    with pytest.raises(StateTransitionError, match="illegal transition"):
        machine.transition(MachineState.RUNNING, "automatic recovery")


def test_latched_stop_requires_explicit_reset():
    machine = StateMachine(MachineState.LATCHED_STOP)
    with pytest.raises(StateTransitionError, match="requires zero velocity"):
        machine.reset_latched_stop("operator reset", velocity_is_zero=False)
    change = machine.reset_latched_stop("operator reset", velocity_is_zero=True, timestamp=4.0)
    assert change.current is MachineState.READY

