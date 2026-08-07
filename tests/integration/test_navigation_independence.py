import threading
import time

from core.safety_limits import BaseCommandSafety, SafetyConfig


def test_planner_block_does_not_block_supervisor():
    safety = BaseCommandSafety(
        SafetyConfig(
            command_publish_hz=50.0,
            command_ttl_sec=0.1,
            max_linear_velocity=0.45,
            max_angular_velocity=1.2,
            max_linear_acceleration=100.0,
            max_angular_acceleration=100.0,
            zero_publish_count_on_shutdown=5,
        )
    )
    now = time.monotonic()
    safety.receive_desired(0.2, 0.0, now, now)
    outputs = []
    stop = threading.Event()

    def supervisor_timer():
        deadline = time.monotonic()
        while not stop.is_set():
            tick_now = time.monotonic()
            outputs.append(safety.tick(tick_now))
            deadline += 0.02
            stop.wait(max(0.0, deadline - time.monotonic()))

    thread = threading.Thread(target=supervisor_timer, daemon=True)
    thread.start()
    try:
        # Simulate a blocked A* call in the separate navigation process.
        time.sleep(3.0)
    finally:
        stop.set()
        thread.join(timeout=1.0)
    assert len(outputs) >= 100
    assert outputs[-1].command.is_zero
    assert outputs[-1].stop_reason == "command_timeout"

