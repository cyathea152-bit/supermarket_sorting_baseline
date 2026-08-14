#!/usr/bin/env python3
"""R1 controller: search randomized products and stop after a stable 3D lock.

This node intentionally publishes only base velocity and head position commands.
It has no arm or gripper publisher and cannot advance into a grasp phase.
"""

import json
import math
from dataclasses import dataclass

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from std_msgs.msg import Float64MultiArray, String

from perception.random_target_lock import (
    LockConfig,
    MultiFrameTargetLock,
    SearchState,
    SearchTimeoutTracker,
    TargetObservation,
)
from perception.target_selector import current_task_target


YELLOW_MID_Y = 2.475
GRASP_YAW = math.pi / 2.0 - math.radians(11.0)


@dataclass(frozen=True)
class ObservationPoint:
    name: str
    route: tuple[tuple[float, float], ...]
    final_yaw: float
    head_yaw: float | None
    head_pitch: float | None


# These are the two already-public, previously exercised points from
# client_task_1.ROUTE_TO_SHELF.  They are generic shelf views: no product kind,
# instance id, or server layout coordinate is associated with either point.
FIXED_SEARCH_OBSERVATIONS = (
    ObservationPoint(
        "aisle_overview",
        ((1.92, YELLOW_MID_Y),),
        GRASP_YAW,
        0.0,
        -0.6,
    ),
    ObservationPoint(
        "shelf_approach",
        ((1.92, YELLOW_MID_Y), (0.852, YELLOW_MID_Y)),
        GRASP_YAW,
        0.0,
        -0.6,
    ),
)


def wrap_to_pi(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def stamp_seconds(value):
    if not isinstance(value, dict):
        raise ValueError("timestamp must be an object")
    return float(value["sec"]) + float(value["nanosec"]) * 1e-9


class RandomTargetSearchNode(Node):
    def __init__(self):
        super().__init__("random_target_search_r1")
        self.lock = MultiFrameTargetLock(
            LockConfig(
                required_samples=5,
                history_size=10,
                max_position_std_m=(0.06, 0.06, 0.08),
                max_jump_m=0.15,
                max_sensor_skew_s=0.20,
            )
        )
        self.search = SearchTimeoutTracker(
            len(FIXED_SEARCH_OBSERVATIONS) + 1, dwell_s=1.0, timeout_s=4.0
        )
        self.observations = ()
        self.current_task_id = None
        self.base_xy = None
        self.base_yaw = 0.0
        self.nav_idx = 0
        self.nav_mode = "turn"
        self.last_state = None
        self.lock_published = False

        self.rate_hz = 30.0
        self.dt = 1.0 / self.rate_hz
        self.pos_tol = 0.06
        self.turn_tol = 0.03
        self.max_lin = 0.45
        self.max_ang = 1.2
        self.max_lin_acc = 0.8
        self.max_ang_acc = 5.0
        self.des_lin = self.des_ang = 0.0
        self.cur_lin = self.cur_ang = 0.0

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 5)
        self.head_pub = self.create_publisher(
            Float64MultiArray, "/head_forward_position_controller/commands", 5
        )
        self.state_pub = self.create_publisher(
            String, "/supermarket_sorting/r1_state", latched_qos
        )
        self.result_pub = self.create_publisher(
            String, "/supermarket_sorting/r1_target_lock", latched_qos
        )
        self.create_subscription(
            Odometry,
            "/slamware_ros_sdk_server_node/odom",
            self.odom_cb,
            10,
        )
        self.create_subscription(
            String, "/supermarket_sorting/task", self.task_cb, latched_qos
        )
        self.create_subscription(
            String,
            "/kele/localization_diagnostics",
            self.localization_cb,
            10,
        )
        self.timer = self.create_timer(self.dt, self.tick)
        self.get_logger().info(
            "R1 controller ready: WAIT_TASK; arm/gripper publishers absent; "
            "random_obstacles_allowed=false"
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_cb(self, message):
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        self.base_xy = np.asarray((position.x, position.y), dtype=float)
        self.base_yaw = Rotation.from_quat(
            (orientation.x, orientation.y, orientation.z, orientation.w)
        ).as_euler("xyz")[2]
        self.initialize_observations()

    def initialize_observations(self):
        """Capture the public task-start pose as a far shelf overview.

        The first view is dynamic and contains no product/layout prior.  It also
        preserves the server's initial head pose, matching the trained far-view
        image distribution.  The return route uses the already verified aisle
        waypoint before coming back to this public odometry pose.
        """

        if (
            self.observations
            or self.base_xy is None
            or self.lock.state == SearchState.WAIT_TASK
        ):
            return
        origin = tuple(map(float, self.base_xy))
        start = ObservationPoint(
            "task_start_overview",
            ((1.92, YELLOW_MID_Y), origin),
            float(self.base_yaw),
            None,
            None,
        )
        self.observations = (start,) + FIXED_SEARCH_OBSERVATIONS
        self.get_logger().info(
            f"SEARCH public start view captured: xy={origin} yaw={self.base_yaw:.3f}"
        )

    def task_cb(self, message):
        try:
            task = current_task_target(message.data)
        except ValueError as exc:
            self.get_logger().warning(f"invalid task message: {exc}")
            return
        task_id = task.task_id if task else None
        task_kind = task.kind if task else None
        if task_id == self.current_task_id and task_kind == self.lock.target_kind:
            return
        self.current_task_id = task_id
        self.lock.set_target(task_kind)
        self.observations = ()
        self.search.reset()
        self.reset_navigation()
        self.lock_published = False
        self.initialize_observations()
        self.get_logger().info(
            f"TASK target changed: id={task_id!r} kind={task_kind!r}; "
            f"state={self.lock.state.value}"
        )

    def localization_cb(self, message):
        now = self.now()
        self.search.note_vision_frame(now)
        if not self.search.ready(now):
            return
        if self.lock.state not in {
            SearchState.SEARCH_TARGET,
            SearchState.TARGET_CANDIDATE,
            SearchState.TARGET_3D_VALIDATE,
        }:
            return
        try:
            payload = json.loads(message.data)
            if payload.get("task_kind") != self.lock.target_kind:
                return
            if not payload.get("target_valid", False):
                return
            rgb_stamp = stamp_seconds(payload["rgb_stamp"])
            depth_stamp = stamp_seconds(payload["depth_stamp"])
            joint_stamp = stamp_seconds(payload["joint_stamp"])
            observations = []
            for candidate in payload.get("candidates", ()):
                if not candidate.get("valid", False):
                    continue
                observations.append(
                    TargetObservation(
                        kind=str(candidate["class_name"]),
                        confidence=float(candidate["confidence"]),
                        bbox_xyxy=(
                            float(candidate["bbox_x1"]),
                            float(candidate["bbox_y1"]),
                            float(candidate["bbox_x2"]),
                            float(candidate["bbox_y2"]),
                        ),
                        rgb_stamp=rgb_stamp,
                        depth_stamp=depth_stamp,
                        joint_stamp=joint_stamp,
                        camera_xyz=(
                            float(candidate["camera_x"]),
                            float(candidate["camera_y"]),
                            float(candidate["camera_z"]),
                        ),
                        base_xyz=(
                            float(candidate["base_x"]),
                            float(candidate["base_y"]),
                            float(candidate["base_z"]),
                        ),
                        depth_valid_ratio=float(candidate["depth_valid_ratio"]),
                    )
                )
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"invalid localization diagnostics: {exc}")
            return

        observation = self.lock.choose_observation(observations)
        if observation is None:
            return
        previous = self.lock.state
        if self.lock.observe(observation) and self.lock.state != previous:
            self.get_logger().info(
                f"R1 state: {previous.value} -> {self.lock.state.value}; "
                f"kind={observation.kind} samples={len(self.lock.samples)}"
            )
        if self.lock.state == SearchState.TARGET_LOCKED:
            self.publish_lock_once()

    def set_twist(self, linear, angular):
        self.des_lin = float(np.clip(linear, -self.max_lin, self.max_lin))
        self.des_ang = float(np.clip(angular, -self.max_ang, self.max_ang))

    def ramp_and_publish_twist(self, hard_stop=False):
        if hard_stop:
            self.des_lin = self.des_ang = 0.0
            self.cur_lin = self.cur_ang = 0.0
        else:
            linear_step = self.max_lin_acc * self.dt
            angular_step = self.max_ang_acc * self.dt
            self.cur_lin += float(
                np.clip(self.des_lin - self.cur_lin, -linear_step, linear_step)
            )
            self.cur_ang += float(
                np.clip(self.des_ang - self.cur_ang, -angular_step, angular_step)
            )
        command = Twist()
        command.linear.x = self.cur_lin
        command.angular.z = self.cur_ang
        self.cmd_vel_pub.publish(command)

    def follow_current_route(self):
        observation = self.observations[self.search.index]
        # On the first visit the robot is already at the freshly captured task
        # start view.  On later cycles, use its explicit safe return route.
        if self.search.index == 0 and self.search.visited_count == 0:
            self.set_twist(0.0, 0.0)
            return True
        if self.nav_idx < len(observation.route):
            target = np.asarray(observation.route[self.nav_idx], dtype=float)
            delta = target - self.base_xy
            distance = float(np.linalg.norm(delta))
            yaw_error = wrap_to_pi(math.atan2(delta[1], delta[0]) - self.base_yaw)
            if self.nav_mode == "turn":
                self.set_twist(0.0, 2.2 * yaw_error)
                if abs(yaw_error) < self.turn_tol:
                    self.nav_mode = "drive"
            elif distance < self.pos_tol:
                self.nav_idx += 1
                self.nav_mode = "turn"
                self.set_twist(0.0, 0.0)
            else:
                angular = 0.0 if abs(yaw_error) < 0.05 or distance < 0.25 else 2.2 * yaw_error
                alignment = max(0.0, math.cos(yaw_error))
                self.set_twist(distance * alignment, angular)
            return False

        yaw_error = wrap_to_pi(observation.final_yaw - self.base_yaw)
        self.set_twist(0.0, 1.8 * yaw_error)
        if abs(yaw_error) < self.turn_tol:
            self.set_twist(0.0, 0.0)
            return True
        return False

    def reset_navigation(self):
        self.nav_idx = 0
        self.nav_mode = "turn"

    def publish_state(self):
        state = self.lock.state.value
        if state == self.last_state:
            return
        self.last_state = state
        self.state_pub.publish(String(data=state))
        self.get_logger().info(f"R1_STATE = {state}")

    def publish_lock_once(self):
        if self.lock_published or self.lock.result is None:
            return
        self.lock_published = True
        result = self.lock.result
        payload = {
            "state": SearchState.TARGET_LOCKED.value,
            "target_kind": result.kind,
            "confidence": result.confidence,
            "camera_xyz_m": result.camera_xyz_m,
            "base_xyz_m": result.base_xyz_m,
            "sample_count": result.sample_count,
            "position_std_m": result.position_std_m,
            "max_jump_m": result.max_jump_m,
            "depth_valid_ratio": result.depth_valid_ratio,
            "observation_points_visited": self.search.visited_count,
            "grasp_allowed": False,
            "random_obstacles_allowed": False,
        }
        self.result_pub.publish(
            String(data=json.dumps(payload, separators=(",", ":"), allow_nan=False))
        )
        log = self.get_logger().info
        log("R1_RANDOM_TARGET_SEARCH = PASS")
        log(f"R1_TARGET_KIND = {result.kind}")
        log("R1_TARGET_FOUND = true")
        log("R1_TARGET_3D_LOCK = PASS")
        log(f"R1_TARGET_CONFIDENCE = {result.confidence:.6f}")
        log(f"R1_CAMERA_XYZ_M = {list(result.camera_xyz_m)}")
        log(f"R1_BASE_XYZ_M = {list(result.base_xyz_m)}")
        log(f"R1_VALID_SAMPLES = {result.sample_count}")
        log(f"R1_POSITION_STD_M = {list(result.position_std_m)}")
        log(f"R1_MAX_JUMP_M = {result.max_jump_m:.6f}")
        log(f"R1_DEPTH_VALID_RATIO = {result.depth_valid_ratio:.6f}")
        log("R1_GRASP_ALLOWED = false")
        log("R1_RANDOM_OBSTACLES_ALLOWED = false")

    def tick(self):
        self.publish_state()
        if self.lock.state == SearchState.TARGET_LOCKED:
            self.set_twist(0.0, 0.0)
            self.ramp_and_publish_twist(hard_stop=True)
            return
        if self.lock.state == SearchState.WAIT_TASK or self.base_xy is None:
            self.set_twist(0.0, 0.0)
            self.ramp_and_publish_twist()
            return

        if self.search.parked_at is None:
            if self.follow_current_route():
                self.ramp_and_publish_twist(hard_stop=True)
                self.search.mark_parked(self.now())
                point = self.observations[self.search.index]
                if point.head_yaw is not None and point.head_pitch is not None:
                    self.head_pub.publish(
                        Float64MultiArray(data=[point.head_yaw, point.head_pitch])
                    )
                self.get_logger().info(
                    f"SEARCH parked at {point.name}; visited={self.search.visited_count}; "
                    "waiting for stable task-kind detections"
                )
            else:
                self.ramp_and_publish_twist()
            return

        self.set_twist(0.0, 0.0)
        self.ramp_and_publish_twist(hard_stop=True)
        if self.search.advance_if_timed_out(self.now()):
            old_state = self.lock.state
            self.lock.resume_search()
            self.reset_navigation()
            point = self.observations[self.search.index]
            self.get_logger().info(
                f"SEARCH no stable target at previous view; continuing to {point.name}; "
                f"old_state={old_state.value}; no fallback"
            )

    def destroy_node(self):
        try:
            self.ramp_and_publish_twist(hard_stop=True)
        finally:
            return super().destroy_node()


def main():
    rclpy.init()
    node = RandomTargetSearchNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
