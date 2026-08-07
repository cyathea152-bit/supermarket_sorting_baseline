import threading
import time

from core.safety_limits import BaseCommandSafety, SafetyConfig


class SupervisorTimerHarness:
    """Small fixed-rate stand-in for the independent ROS supervisor process."""

    def __init__(self, ttl=0.1, hz=50.0):
        self.guard = BaseCommandSafety(
            SafetyConfig(
                command_publish_hz=hz,
                command_ttl_sec=ttl,
                max_linear_velocity=0.45,
                max_angular_velocity=1.2,
                max_linear_acceleration=100.0,
                max_angular_acceleration=100.0,
                zero_publish_count_on_shutdown=5,
            )
        )
        self.period = 1.0 / hz
        self.outputs = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        now = time.monotonic()
        self.guard.receive_desired(0.2, 0.0, stamp=now, now=now)
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=1.0)

    def _run(self):
        deadline = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            self.outputs.append((now, self.guard.tick(now)))
            deadline += self.period
            self._stop.wait(max(0.0, deadline - time.monotonic()))


def test_supervisor_timer_runs_when_controller_blocks():
    harness = SupervisorTimerHarness(ttl=0.08, hz=50.0)
    harness.start()
    try:
        # This is the upper-controller thread; its blocking does not own the timer.
        time.sleep(0.25)
    finally:
        harness.stop()

    assert len(harness.outputs) >= 8
    assert any(not output.command.is_zero for _, output in harness.outputs)
    assert harness.outputs[-1][1].command.is_zero
    assert harness.outputs[-1][1].stop_reason == "command_timeout"


def test_yolo_like_block_does_not_prevent_timeout_stop():
    ttl = 0.25
    harness = SupervisorTimerHarness(ttl=ttl, hz=50.0)
    harness.start()
    blocked_at = time.monotonic()
    try:
        # Model inference can synchronously block this controller for three seconds.
        time.sleep(3.0)
    finally:
        harness.stop()

    timeout_zeroes = [
        observed_at
        for observed_at, output in harness.outputs
        if output.command.is_zero and output.stop_reason == "command_timeout"
    ]
    assert timeout_zeroes
    assert timeout_zeroes[0] - blocked_at <= ttl + 0.08
    assert len(timeout_zeroes) >= 100
