#!/usr/bin/env python3
"""Independent safety supervisor for baseline base velocity commands."""

from __future__ import annotations

import json
import math
import queue
import signal
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from core.safety_limits import BaseCommandSafety, SafetyConfig, SafetyOutput


DESIRED_CMD_TOPIC = "/baseline/cmd_vel_desired"
SERVER_CMD_TOPIC = "/cmd_vel"


class AsyncJsonlLogger:
    """Bounded, non-blocking producer with a dedicated file-writer thread."""

    def __init__(self, path: str, queue_capacity: int = 4096):
        if queue_capacity < 1:
            raise ValueError("queue_capacity must be positive")
        log_path = Path(path).expanduser()
        log_path.parent.mkdir(parents=True, exist_ok=True)
        self._stream = log_path.open("a", encoding="utf-8", buffering=1)
        self._queue: queue.Queue[dict[str, Any]] = queue.Queue(queue_capacity)
        self._stopping = threading.Event()
        self._dropped = 0
        self._thread = threading.Thread(
            target=self._write_loop,
            name="base-command-jsonl-writer",
            daemon=True,
        )
        self._thread.start()

    @property
    def dropped_records(self) -> int:
        return self._dropped

    def emit(self, record: dict[str, Any]) -> None:
        try:
            self._queue.put_nowait(record)
        except queue.Full:
            self._dropped += 1

    def close(self, timeout_sec: float = 2.0) -> None:
        self._stopping.set()
        self._thread.join(timeout=timeout_sec)
        self._stream.flush()
        self._stream.close()

    def _write_loop(self) -> None:
        while not self._stopping.is_set() or not self._queue.empty():
            try:
                record = self._queue.get(timeout=0.05)
            except queue.Empty:
                continue
            self._stream.write(
                json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n"
            )


class BaseCommandSupervisor(Node):
    """Filter desired commands and publish the only server-facing ``/cmd_vel``."""

    def __init__(self):
        super().__init__("base_command_supervisor")
        defaults = SafetyConfig()
        config = SafetyConfig(
            command_publish_hz=float(
                self.declare_parameter(
                    "command_publish_hz", defaults.command_publish_hz
                ).value
            ),
            command_ttl_sec=float(
                self.declare_parameter("command_ttl_sec", defaults.command_ttl_sec).value
            ),
            max_linear_velocity=float(
                self.declare_parameter(
                    "max_linear_velocity", defaults.max_linear_velocity
                ).value
            ),
            max_angular_velocity=float(
                self.declare_parameter(
                    "max_angular_velocity", defaults.max_angular_velocity
                ).value
            ),
            max_linear_acceleration=float(
                self.declare_parameter(
                    "max_linear_acceleration", defaults.max_linear_acceleration
                ).value
            ),
            max_angular_acceleration=float(
                self.declare_parameter(
                    "max_angular_acceleration", defaults.max_angular_acceleration
                ).value
            ),
            zero_publish_count_on_shutdown=int(
                self.declare_parameter(
                    "zero_publish_count_on_shutdown",
                    defaults.zero_publish_count_on_shutdown,
                ).value
            ),
        )
        log_path = str(
            self.declare_parameter(
                "log_path", "/tmp/m1_cmd_vel_trace.jsonl"
            ).value
        )
        queue_capacity = int(
            self.declare_parameter("log_queue_capacity", 4096).value
        )

        self.safety = BaseCommandSafety(config)
        self._config = config
        self._trace_logger = AsyncJsonlLogger(log_path, queue_capacity)
        self._desired_linear_x = 0.0
        self._desired_angular_z = 0.0
        self._publisher = self.create_publisher(Twist, SERVER_CMD_TOPIC, 10)
        self._subscription = self.create_subscription(
            TwistStamped,
            DESIRED_CMD_TOPIC,
            self._desired_callback,
            10,
        )
        self._timer = self.create_timer(
            1.0 / config.command_publish_hz,
            self._publish_tick,
        )
        self.get_logger().info(
            "base command supervisor ready: desired=%s output=%s ttl=%.3fs rate=%.1fHz"
            % (
                DESIRED_CMD_TOPIC,
                SERVER_CMD_TOPIC,
                config.command_ttl_sec,
                config.command_publish_hz,
            )
        )

    def _clock_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _desired_callback(self, message: TwistStamped) -> None:
        stamp = float(message.header.stamp.sec) + float(
            message.header.stamp.nanosec
        ) * 1e-9
        self._desired_linear_x = float(message.twist.linear.x)
        self._desired_angular_z = float(message.twist.angular.z)
        accepted = self.safety.receive_desired(
            self._desired_linear_x,
            self._desired_angular_z,
            stamp=stamp,
            now=self._clock_seconds(),
        )
        if not accepted and (
            not math.isfinite(self._desired_linear_x)
            or not math.isfinite(self._desired_angular_z)
        ):
            self.get_logger().error("rejected non-finite desired base command")

    def _publish_tick(self) -> None:
        output = self.safety.tick(self._clock_seconds())
        self._publish_output(output)

    def _publish_output(self, output: SafetyOutput) -> None:
        message = Twist()
        message.linear.x = output.command.linear_x
        message.angular.z = output.command.angular_z
        self._publisher.publish(message)
        self._trace_logger.emit(
            {
                "timestamp": datetime.now(timezone.utc).isoformat(),
                "desired_linear_x": self._desired_linear_x,
                "desired_angular_z": self._desired_angular_z,
                "published_linear_x": output.command.linear_x,
                "published_angular_z": output.command.angular_z,
                "command_age": output.command_age,
                "safety_state": output.safety_state.value,
                "stop_reason": output.stop_reason,
                "clamp_reason": list(output.clamp_reason),
                "command_sequence": output.command_sequence,
            }
        )

    # Reserved safety-override interface for later obstacle and operator layers.
    def set_external_stop(self, reason: str) -> None:
        self.safety.set_external_stop(reason, self._clock_seconds())

    def clear_recoverable_stop(self) -> None:
        self.safety.clear_recoverable_stop(self._clock_seconds())

    def latch_danger_stop(self, reason: str) -> None:
        self.safety.latch_danger_stop(reason, self._clock_seconds())

    def reset_latched_stop(self) -> None:
        self.safety.reset_latched_stop(self._clock_seconds())

    def publish_shutdown_zeroes(self) -> None:
        """Immediately stop, then repeat zero commands before context shutdown."""

        self._timer.cancel()
        zero = Twist()
        interval = min(1.0 / self._config.command_publish_hz, 0.02)
        for _ in range(self._config.zero_publish_count_on_shutdown):
            self._publisher.publish(zero)
            time.sleep(interval)
        self._trace_logger.close()
        if self._trace_logger.dropped_records:
            self.get_logger().warning(
                f"dropped {self._trace_logger.dropped_records} JSONL records"
            )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = BaseCommandSupervisor()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    stop_requested = threading.Event()

    def request_stop(_signum, _frame) -> None:
        stop_requested.set()

    previous_sigint = signal.signal(signal.SIGINT, request_stop)
    previous_sigterm = signal.signal(signal.SIGTERM, request_stop)
    try:
        while not stop_requested.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        if rclpy.ok():
            node.publish_shutdown_zeroes()
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGINT, previous_sigint)
        signal.signal(signal.SIGTERM, previous_sigterm)


if __name__ == "__main__":
    main()
