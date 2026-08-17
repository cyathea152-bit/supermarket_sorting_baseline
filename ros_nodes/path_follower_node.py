#!/usr/bin/env python3
"""Local rolling-map navigator publishing only desired TwistStamped commands."""

from __future__ import annotations

import math
import signal
import threading
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from core.path_follower import PathFollower, PathFollowerConfig, final_yaw_rate
from core.scan_safety import ScanSafetyConfig, evaluate_scan
from core.sensor_health import SensorHealthConfig, SensorHealthMonitor
from navigation.a_star import AStarPlanner
from navigation.costmap import CostmapConfig, Pose2D, RollingLocalCostmap
from navigation.planner_types import PlanRequest


DESIRED_TOPIC = "/baseline/cmd_vel_desired"


def _yaw_from_quaternion(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class PathFollowerNode(Node):
    def __init__(self):
        super().__init__("m2_path_follower")
        self._goal = (
            float(self.declare_parameter("goal_x", 1.92).value),
            float(self.declare_parameter("goal_y", -1.50).value),
        )
        goal_yaw_parameter = float(self.declare_parameter("goal_yaw", 999.0).value)
        self._goal_yaw = goal_yaw_parameter if -math.pi <= goal_yaw_parameter <= math.pi else None
        self._goal_yaw_tolerance = float(self.declare_parameter("goal_yaw_tolerance", 0.03).value)
        self._final_yaw_kp = float(self.declare_parameter("final_yaw_kp", 1.5).value)
        self._final_yaw_max_speed = float(self.declare_parameter("final_yaw_max_speed", 0.35).value)
        follower_config = PathFollowerConfig(
            linear_speed=float(self.declare_parameter("linear_speed", 0.22).value),
            max_angular_speed=float(self.declare_parameter("max_angular_speed", 1.0).value),
            heading_kp=float(self.declare_parameter("heading_kp", 2.0).value),
            lookahead_distance=float(self.declare_parameter("lookahead_distance", 0.35).value),
            goal_tolerance=float(self.declare_parameter("goal_tolerance", 0.15).value),
            path_deviation_threshold=float(
                self.declare_parameter("path_deviation_threshold", 0.50).value
            ),
            no_progress_timeout_sec=float(
                self.declare_parameter("no_progress_timeout_sec", 8.0).value
            ),
            minimum_progress_distance=float(
                self.declare_parameter("minimum_progress_distance", 0.05).value
            ),
            obstacle_stop_replan_count=int(
                self.declare_parameter("obstacle_stop_replan_count", 2).value
            ),
            replan_cooldown_sec=float(
                self.declare_parameter("replan_cooldown_sec", 1.0).value
            ),
        )
        costmap_config = CostmapConfig(
            resolution=float(self.declare_parameter("resolution", 0.10).value),
            width=float(self.declare_parameter("width", 6.0).value),
            height=float(self.declare_parameter("height", 6.0).value),
            robot_radius=float(self.declare_parameter("robot_radius", 0.22).value),
            inflation_radius=float(self.declare_parameter("inflation_radius", 0.18).value),
            obstacle_ttl_sec=float(self.declare_parameter("obstacle_ttl_sec", 2.0).value),
            occupied_threshold=int(self.declare_parameter("occupied_threshold", 1).value),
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
        self._follower = PathFollower(follower_config)
        self._costmap = RollingLocalCostmap(costmap_config)
        self._planner = AStarPlanner(
            default_timeout_sec=float(self.declare_parameter("planning_timeout_sec", 0.20).value)
        )
        self._scan_config = ScanSafetyConfig(
            minimum_valid_points=int(self.declare_parameter("minimum_valid_points", 8).value),
            minimum_obstacle_cluster_points=int(
                self.declare_parameter("minimum_obstacle_cluster_points", 3).value
            ),
        )
        self._health = SensorHealthMonitor(health_config, start_time=time.monotonic())
        self._pose: Pose2D | None = None
        self._last_scan = None
        self._path_map_version: int | None = None
        self._last_plan_time = -math.inf
        self._goal_reported = False
        self.completed = False
        self.plan_count = 0
        self.replan_count = 0
        self._publisher = self.create_publisher(
            TwistStamped, "/baseline/cmd_vel_desired", 10
        )
        self.create_subscription(
            LaserScan, "/slamware_ros_sdk_server_node/scan", self._scan_callback, 10
        )
        self.create_subscription(
            Odometry, "/slamware_ros_sdk_server_node/odom", self._odom_callback, 10
        )
        self.create_subscription(TFMessage, "/tf", self._tf_callback, 10)
        self._timer = self.create_timer(0.05, self._tick)
        self.get_logger().info(
            f"m2 path follower ready; goal=({self._goal[0]:.3f},{self._goal[1]:.3f})"
        )

    def _now(self) -> float:
        return time.monotonic()

    def _scan_callback(self, message: LaserScan) -> None:
        now = self._now()
        decision = evaluate_scan(message, self._scan_config)
        self._health.mark_scan(now, decision.valid)
        if decision.valid and self._pose is not None:
            self._costmap.update_scan(message, self._pose, now)
        self._last_scan = message

    def _odom_callback(self, message: Odometry) -> None:
        pose = message.pose.pose
        position = pose.position
        valid = all(math.isfinite(float(value)) for value in (position.x, position.y, position.z))
        self._health.mark_odom(self._now(), valid)
        if valid:
            self._pose = Pose2D(position.x, position.y, _yaw_from_quaternion(pose.orientation))

    def _tf_callback(self, message: TFMessage) -> None:
        self._health.mark_tf(self._now(), bool(message.transforms))

    def _tick(self) -> None:
        now = self._now()
        snapshot = self._health.snapshot(now)
        if self._pose is None or not snapshot.ready:
            self._publish(0.0, 0.0)
            return
        if not self._follower.path or self._path_map_version is None:
            self._plan(now)
        output = self._follower.tick(
            self._pose,
            now,
            costmap=self._costmap,
            sensors_ready=snapshot.ready,
        )
        if output.replan_requested:
            self._plan(now)
            output = self._follower.tick(
                self._pose,
                now,
                costmap=self._costmap,
                sensors_ready=snapshot.ready,
            )
        if output.reached_goal and self._goal_yaw is not None:
            angular, aligned = final_yaw_rate(
                self._pose.yaw,
                self._goal_yaw,
                tolerance=self._goal_yaw_tolerance,
                kp=self._final_yaw_kp,
                maximum=self._final_yaw_max_speed,
            )
            self._publish(0.0, angular)
            if not aligned:
                return
        else:
            self._publish(output.command.linear_x, output.command.angular_z)
        if output.reached_goal and not self._goal_reported:
            self.get_logger().info("m2 path follower reached configured goal")
            self._goal_reported = True
            self.completed = True

    def _plan(self, now: float) -> None:
        if now - self._last_plan_time < self._follower.config.replan_cooldown_sec:
            return
        if self._pose is None:
            return
        had_path = bool(self._follower.path)
        result = self._planner.plan(
            self._costmap,
            PlanRequest((self._pose.x, self._pose.y), self._goal),
        )
        self.plan_count += 1
        if had_path:
            self.replan_count += 1
        self._last_plan_time = now
        if not result.success:
            self._follower.cancel()
            self.get_logger().warning(
                f"planning failed: reason={result.reason} expanded={result.expanded_nodes}"
            )
            return
        self._follower.set_path(result.path, now)
        self._follower.mark_replanned(now)
        self._path_map_version = result.map_version
        self._goal_reported = False
        self.get_logger().info(
            f"plan accepted: plans={self.plan_count} replans={self.replan_count} "
            f"points={len(result.path)} expanded={result.expanded_nodes} "
            f"planning_time={result.planning_time:.6f}s map_version={result.map_version}"
        )

    def _publish(self, linear_x: float, angular_z: float) -> None:
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "base_footprint"
        message.twist.linear.x = float(linear_x)
        message.twist.angular.z = float(angular_z)
        self._publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PathFollowerNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    stop_requested = threading.Event()

    def request_stop(_signum, _frame):
        stop_requested.set()

    previous_sigint = signal.signal(signal.SIGINT, request_stop)
    previous_sigterm = signal.signal(signal.SIGTERM, request_stop)
    try:
        while not stop_requested.is_set() and not node.completed and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node._publish(0.0, 0.0)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGINT, previous_sigint)
        signal.signal(signal.SIGTERM, previous_sigterm)


if __name__ == "__main__":
    main()
