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
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

from core.scan_safety import ScanSafetyConfig, ScanSafetyDecision, evaluate_scan
from core.sensor_health import SensorHealthConfig, SensorHealthMonitor
from core.safety_limits import (
    BaseCommandSafety,
    SafetyConfig,
    SafetyOutput,
    VelocityOverride,
)
from core.safety_reasons import SafetyReason


DESIRED_CMD_TOPIC = "/baseline/cmd_vel_desired"
SERVER_CMD_TOPIC = "/cmd_vel"
MANIPULATION_LOCK_TOPIC = "/baseline/manipulation_lock"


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
        scan_config = ScanSafetyConfig(
            front_sector_angle_deg=float(self.declare_parameter("front_sector_angle_deg", 60.0).value),
            side_sector_angle_deg=float(self.declare_parameter("side_sector_angle_deg", 50.0).value),
            rear_sector_angle_deg=float(self.declare_parameter("rear_sector_angle_deg", 60.0).value),
            emergency_stop_distance=float(self.declare_parameter("emergency_stop_distance", 0.55).value),
            slowdown_start_distance=float(self.declare_parameter("slowdown_start_distance", 1.20).value),
            side_stop_distance=float(self.declare_parameter("side_stop_distance", 0.50).value),
            rear_stop_distance=float(self.declare_parameter("rear_stop_distance", 0.50).value),
            minimum_valid_points=int(self.declare_parameter("minimum_valid_points", 8).value),
            minimum_obstacle_cluster_points=int(
                self.declare_parameter("minimum_obstacle_cluster_points", 3).value
            ),
        )
        health_config = SensorHealthConfig(
            scan_timeout_sec=float(self.declare_parameter("scan_timeout_sec", 1.1).value),
            scan_recovery_frames=int(self.declare_parameter("scan_recovery_frames", 3).value),
            odom_timeout_sec=float(self.declare_parameter("odom_timeout_sec", 0.30).value),
            tf_timeout_sec=float(self.declare_parameter("tf_timeout_sec", 0.30).value),
            sensor_startup_grace_sec=float(
                self.declare_parameter("sensor_startup_grace_sec", 2.0).value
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
        self._scan_config = scan_config
        self._health = SensorHealthMonitor(health_config, start_time=time.monotonic())
        self._scan_decision: ScanSafetyDecision | None = None
        self._health_snapshot = self._health.snapshot(time.monotonic())
        self._trace_logger = AsyncJsonlLogger(log_path, queue_capacity)
        self._desired_linear_x = 0.0
        self._desired_angular_z = 0.0
        self._manipulation_locked = False
        self._publisher = self.create_publisher(Twist, SERVER_CMD_TOPIC, 10)
        self._subscription = self.create_subscription(
            TwistStamped,
            DESIRED_CMD_TOPIC,
            self._desired_callback,
            10,
        )
        self._scan_subscription = self.create_subscription(
            LaserScan,
            "/slamware_ros_sdk_server_node/scan",
            self._scan_callback,
            10,
        )
        self._odom_subscription = self.create_subscription(
            Odometry,
            "/slamware_ros_sdk_server_node/odom",
            self._odom_callback,
            10,
        )
        self._tf_subscription = self.create_subscription(
            TFMessage,
            "/tf",
            self._tf_callback,
            10,
        )
        self._manipulation_lock_subscription = self.create_subscription(
            Bool,
            MANIPULATION_LOCK_TOPIC,
            self._manipulation_lock_callback,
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

    def _scan_callback(self, message: LaserScan) -> None:
        now = time.monotonic()
        decision = evaluate_scan(message, self._scan_config)
        self._scan_decision = decision
        self._health.mark_scan(now, decision.valid)
        if decision.valid:
            self.safety.clear_sensor_stop(SafetyReason.SCAN_STALE, now)
            if self._health.snapshot(now).scan_ready:
                self.safety.clear_sensor_stop(SafetyReason.SCAN_INVALID, now)
            else:
                self.safety.set_sensor_stop(
                    SafetyReason.SCAN_INVALID,
                    now,
                    source="scan_recovery",
                    clear_condition="consecutive_valid_scan_frames",
                )
            self._update_obstacle_reasons(decision, now)
            self.safety.set_velocity_override(
                VelocityOverride(
                    linear_scale=decision.linear_scale,
                    block_forward=decision.front_emergency,
                    block_reverse=decision.rear_emergency,
                    block_turn_left=decision.left_side_blocked,
                    block_turn_right=decision.right_side_blocked,
                )
            )
        else:
            self.safety.set_sensor_stop(
                SafetyReason.SCAN_INVALID,
                now,
                source="scan_parser",
                clear_condition="valid_scan_recovery",
            )
            self.safety.set_velocity_override(VelocityOverride(linear_scale=0.0))

    def _update_obstacle_reasons(self, decision: ScanSafetyDecision, now: float) -> None:
        if decision.front_emergency:
            self.safety.set_sensor_stop(
                SafetyReason.FRONT_OBSTACLE_EMERGENCY,
                now,
                source="scan_front_center",
                clear_condition="clear_scan_frame",
            )
        else:
            self.safety.clear_sensor_stop(SafetyReason.FRONT_OBSTACLE_EMERGENCY, now)
        if decision.rear_emergency:
            self.safety.set_sensor_stop(
                SafetyReason.REAR_OBSTACLE,
                now,
                source="scan_rear",
                clear_condition="clear_scan_frame",
            )
        else:
            self.safety.clear_sensor_stop(SafetyReason.REAR_OBSTACLE, now)

    def _odom_callback(self, message: Odometry) -> None:
        now = time.monotonic()
        position = message.pose.pose.position
        valid = all(math.isfinite(float(value)) for value in (position.x, position.y, position.z))
        self._health.mark_odom(now, valid)

    def _tf_callback(self, message: TFMessage) -> None:
        self._health.mark_tf(time.monotonic(), bool(message.transforms))

    def _manipulation_lock_callback(self, message: Bool) -> None:
        """Make arm-motion lock authoritative over any navigation command."""

        now = time.monotonic()
        self._manipulation_locked = bool(message.data)
        if self._manipulation_locked:
            self.safety.set_sensor_stop(
                SafetyReason.MANIPULATION_LOCK,
                now,
                source="manipulation_interlock",
                clear_condition="explicit_unlock",
            )
        else:
            self.safety.clear_sensor_stop(SafetyReason.MANIPULATION_LOCK, now)

    def _sync_health_reasons(self, now: float) -> None:
        self._health_snapshot = self._health.snapshot(now)
        sensor_reasons = {
            SafetyReason.SCAN_STALE.value,
            SafetyReason.SCAN_INVALID.value,
            SafetyReason.ODOM_STALE.value,
            SafetyReason.TF_UNAVAILABLE.value,
        }
        for reason in sensor_reasons:
            if reason in self._health_snapshot.reasons:
                self.safety.set_sensor_stop(
                    reason,
                    now,
                    source="sensor_health",
                    clear_condition="fresh_sensor_data",
                )
            else:
                self.safety.clear_sensor_stop(reason, now)

    def _publish_tick(self) -> None:
        self._sync_health_reasons(time.monotonic())
        output = self.safety.tick(self._clock_seconds())
        self._publish_output(output)

    def _publish_output(self, output: SafetyOutput) -> None:
        message = Twist()
        message.linear.x = output.command.linear_x
        message.angular.z = output.command.angular_z
        self._publisher.publish(message)
        scan_distances = (
            self._scan_decision.sector_distances()
            if self._scan_decision is not None
            else {
                "front_center_distance": None,
                "front_left_distance": None,
                "front_right_distance": None,
                "left_side_distance": None,
                "right_side_distance": None,
                "rear_distance": None,
            }
        )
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
                "active_stop_reasons": [
                    record.reason for record in self.safety.reason_registry.active_records
                ],
                "sensor_health": {
                    "scan_valid": self._health_snapshot.scan_valid,
                    "scan_ready": self._health_snapshot.scan_ready,
                    "odom_valid": self._health_snapshot.odom_valid,
                    "tf_valid": self._health_snapshot.tf_valid,
                },
                **scan_distances,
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
