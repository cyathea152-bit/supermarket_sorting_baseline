import math

import pytest

from core.safety_limits import BaseCommandSafety, SafetyConfig
from core.state_machine import MachineState


def safety(**overrides):
    values = {
        "command_publish_hz": 10.0,
        "command_ttl_sec": 0.25,
        "max_linear_velocity": 0.45,
        "max_angular_velocity": 1.2,
        "max_linear_acceleration": 0.8,
        "max_angular_acceleration": 5.0,
        "zero_publish_count_on_shutdown": 5,
    }
    values.update(overrides)
    return BaseCommandSafety(SafetyConfig(**values))


def test_linear_velocity_is_clamped():
    guard = safety(max_linear_acceleration=100.0)
    guard.receive_desired(4.0, 0.0, stamp=0.0, now=0.0)
    output = guard.tick(0.0)
    assert output.command.linear_x == pytest.approx(0.45)
    assert "linear_velocity_clamped" in output.clamp_reason


def test_angular_velocity_is_clamped():
    guard = safety(max_angular_acceleration=100.0)
    guard.receive_desired(0.0, -4.0, stamp=0.0, now=0.0)
    output = guard.tick(0.0)
    assert output.command.angular_z == pytest.approx(-1.2)
    assert "angular_velocity_clamped" in output.clamp_reason


def test_linear_acceleration_is_limited():
    guard = safety()
    guard.receive_desired(0.4, 0.0, stamp=0.0, now=0.0)
    assert guard.tick(0.0).command.linear_x == pytest.approx(0.08)


def test_angular_acceleration_is_limited():
    guard = safety()
    guard.receive_desired(0.0, 1.0, stamp=0.0, now=0.0)
    assert guard.tick(0.0).command.angular_z == pytest.approx(0.5)


def test_nan_command_becomes_zero():
    guard = safety()
    assert not guard.receive_desired(math.nan, 0.0, stamp=0.0, now=0.0)
    assert guard.tick(0.0).command.is_zero


def test_inf_command_becomes_zero():
    guard = safety()
    assert not guard.receive_desired(0.0, math.inf, stamp=0.0, now=0.0)
    assert guard.tick(0.0).command.is_zero


def test_fresh_command_is_forwarded():
    guard = safety(max_linear_acceleration=100.0)
    guard.receive_desired(0.2, 0.0, stamp=1.0, now=1.0)
    output = guard.tick(1.1)
    assert output.command.linear_x == pytest.approx(0.2)
    assert output.safety_state is MachineState.RUNNING


def test_stale_command_expires_to_zero():
    guard = safety(max_linear_acceleration=100.0)
    guard.receive_desired(0.2, 0.0, stamp=1.0, now=1.0)
    guard.tick(1.0)
    output = guard.tick(1.3)
    assert output.command.is_zero
    assert output.stop_reason == "command_timeout"
    assert output.safety_state is MachineState.RECOVERABLE_STOP


def test_no_command_outputs_zero():
    output = safety().tick(1.0)
    assert output.command.is_zero
    assert output.stop_reason == "no_command"


def test_upper_controller_exit_results_in_zero():
    guard = safety(max_linear_acceleration=100.0)
    guard.receive_desired(0.2, 0.0, stamp=0.0, now=0.0)
    assert not guard.tick(0.0).command.is_zero
    assert guard.tick(1.0).command.is_zero


def test_latched_stop_rejects_nonzero_command():
    guard = safety(max_linear_acceleration=100.0)
    guard.latch_danger_stop("collision", now=0.0)
    assert not guard.receive_desired(0.2, 0.0, stamp=0.1, now=0.1)
    output = guard.tick(0.1)
    assert output.command.is_zero
    assert output.safety_state is MachineState.LATCHED_STOP

