#!/usr/bin/env python3
"""R1 controller: search randomized products and stop after a stable 3D lock.

This node intentionally publishes only base velocity and head position commands.
It has no arm or gripper publisher and cannot advance into a grasp phase.
"""

import argparse
import json
import math
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from std_msgs.msg import Float64MultiArray, String

from common.r15_approach import (
    ApproachPose,
    BaseSettleTracker,
    ReassociationStatus,
    reassociate_candidates,
    observation_route,
    select_observation_pose,
    aisle_aligned_observation_xy,
)
from common.target_snapshot import (
    create_odom_target_snapshot,
    odom_search_guidance_from_runtime_evidence,
)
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
MAX_WORLD_REASSOCIATION_DISTANCE_M = 0.40
NEAR_FIELD_SEARCH_TIMEOUT_S = 5.0
NEAR_FIELD_OBSERVATION_DISTANCE_M = 2.00
NEAR_FIELD_HEAD_PITCH = 0.16


class R15State(str, Enum):
    WORLD_TARGET_SNAPSHOT = "WORLD_TARGET_SNAPSHOT"
    SELECT_OBSERVATION_POINT = "SELECT_OBSERVATION_POINT"
    BASE_APPROACH = "BASE_APPROACH"
    BASE_SETTLE = "BASE_SETTLE"
    NEAR_FIELD_SEARCH = "NEAR_FIELD_SEARCH"
    NEAR_FIELD_3D_VALIDATE = "NEAR_FIELD_3D_VALIDATE"
    NEAR_FIELD_TARGET_LOCKED = "NEAR_FIELD_TARGET_LOCKED"
    NEAR_FIELD_RELOCK_FAILED = "NEAR_FIELD_RELOCK_FAILED"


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
    def __init__(self, resume_guidance=None):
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
            len(FIXED_SEARCH_OBSERVATIONS) + 4, dwell_s=1.0, timeout_s=4.0
        )
        self.observations = ()
        self.current_task_id = None
        self.base_xy = None
        self.base_yaw = 0.0
        self.t_odom_base = None
        self.odom_frame = None
        # R1 localization publishes base_xyz in this documented frame.  The
        # simulator's odometry child_frame_id is empty, so it cannot supply it.
        self.base_frame = "base_link"
        self.nav_idx = 0
        self.nav_mode = "turn"
        self.last_state = None
        self.lock_published = False
        self.odom_snapshot = None
        self.r15_state = None
        self.selected_approach = None
        self.near_lock = MultiFrameTargetLock(self.lock.config)
        self.near_snapshot = None
        self.base_settle = BaseSettleTracker(settle_sec=0.75)
        self.base_settled = False
        self.base_linear_speed = 0.0
        self.base_angular_speed = 0.0
        self.tried_approaches = set()
        self.near_search_started_at = None
        self.resume_guidance = resume_guidance
        self.resume_guidance_activated = False

        self.rate_hz = 30.0
        self.dt = 1.0 / self.rate_hz
        self.pos_tol = 0.06
        self.turn_tol = 0.03
        self.max_lin = 0.45
        self.max_ang = 1.2
        self.des_lin = self.des_ang = 0.0
        self.cur_lin = self.cur_ang = 0.0

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.desired_vel_pub = self.create_publisher(
            Twist, "/baseline/cmd_vel_desired", 5
        )
        self.head_pub = self.create_publisher(
            Float64MultiArray, "/head_forward_position_controller/commands", 5
        )
        self.state_pub = self.create_publisher(
            String, "/supermarket_sorting/r1_state", latched_qos
        )
        self.result_pub = self.create_publisher(
            String, "/supermarket_sorting/r1_target_lock", latched_qos
        )
        self.odom_snapshot_pub = self.create_publisher(
            String, "/supermarket_sorting/r1_5_odom_target", latched_qos
        )
        self.near_lock_pub = self.create_publisher(
            String, "/supermarket_sorting/r1_5_near_target_lock", latched_qos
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
            "R1 controller ready: WAIT_TASK; desired base commands route through "
            "BaseCommandSupervisor; arm/gripper publishers absent; "
            "random_obstacles_allowed=false"
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_cb(self, message):
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        self.base_xy = np.asarray((position.x, position.y), dtype=float)
        odom_rotation = Rotation.from_quat(
            (orientation.x, orientation.y, orientation.z, orientation.w)
        )
        self.base_yaw = odom_rotation.as_euler("xyz")[2]
        self.t_odom_base = np.eye(4)
        self.t_odom_base[:3, :3] = odom_rotation.as_matrix()
        self.t_odom_base[:3, 3] = (position.x, position.y, position.z)
        self.odom_frame = message.header.frame_id
        twist = message.twist.twist
        self.base_linear_speed = float(
            np.linalg.norm((twist.linear.x, twist.linear.y, twist.linear.z))
        )
        self.base_angular_speed = float(
            np.linalg.norm((twist.angular.x, twist.angular.y, twist.angular.z))
        )
        if self.r15_state == R15State.BASE_SETTLE:
            self.base_settled = self.base_settle.update(
                now=self.now(),
                xy_m=self.base_xy,
                linear_speed_mps=self.base_linear_speed,
                angular_speed_rps=self.base_angular_speed,
            )
        self.initialize_observations()
        self.activate_resume_guidance()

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
        start_yaw = float(self.base_yaw)
        start = ObservationPoint(
            "task_start_overview",
            ((1.92, YELLOW_MID_Y), origin),
            start_yaw,
            None,
            None,
        )
        # Before translating to any legacy observation point, cover the full
        # circle from the current public odometry pose.  This also makes a
        # controller restart at a safe near point recover by turning in place
        # instead of incorrectly returning toward the task origin.
        local_scans = tuple(
            ObservationPoint(
                f"task_start_scan_{label}",
                (origin,),
                wrap_to_pi(start_yaw + offset),
                0.0,
                NEAR_FIELD_HEAD_PITCH,
            )
            for label, offset in (
                ("pos120", 2.0 * math.pi / 3.0),
                ("neg120", -2.0 * math.pi / 3.0),
                ("180", math.pi),
            )
        )
        self.observations = (start,) + local_scans + FIXED_SEARCH_OBSERVATIONS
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
        self.odom_snapshot = None
        self.r15_state = None
        self.selected_approach = None
        self.near_lock.set_target(None)
        self.near_snapshot = None
        self.base_settle.reset()
        self.base_settled = False
        self.tried_approaches.clear()
        self.near_search_started_at = None
        self.initialize_observations()
        self.activate_resume_guidance()
        self.get_logger().info(
            f"TASK target changed: id={task_id!r} kind={task_kind!r}; "
            f"state={self.lock.state.value}"
        )

    def activate_resume_guidance(self):
        guidance = self.resume_guidance
        if (
            guidance is None
            or self.resume_guidance_activated
            or self.current_task_id is None
            or self.t_odom_base is None
            or not self.odom_frame
        ):
            return
        if (
            guidance.task_id != self.current_task_id
            or guidance.kind != self.lock.target_kind
        ):
            self.get_logger().warning(
                "R1_5_RESUME_REJECTED: live task id/kind does not match evidence"
            )
            self.resume_guidance = None
            return
        self.odom_snapshot = guidance
        self.resume_guidance_activated = True
        self.r15_state = R15State.SELECT_OBSERVATION_POINT
        self.odom_snapshot_pub.publish(
            String(
                data=json.dumps(
                    guidance.to_dict(), separators=(",", ":"), allow_nan=False
                )
            )
        )
        self.get_logger().info(
            "R1_5_RESUME_GUIDANCE = PASS; same live task; old base lock remains "
            "invalid; guidance is perception-only"
        )

    def localization_cb(self, message):
        now = self.now()
        try:
            payload = json.loads(message.data)
            if payload.get("task_kind") != self.lock.target_kind:
                return
            # A syntactically valid no-target diagnostic is still a completed
            # vision frame.  Count it before the target_valid early return so
            # SEARCH can advance to the next in-place view.
            if self.r15_state is None:
                self.search.note_vision_frame(now)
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

        if self.r15_state in {
            R15State.NEAR_FIELD_SEARCH,
            R15State.NEAR_FIELD_3D_VALIDATE,
        }:
            self.observe_near_field(observations)
            return

        if not self.search.ready(now):
            return
        if self.lock.state not in {
            SearchState.SEARCH_TARGET,
            SearchState.TARGET_CANDIDATE,
            SearchState.TARGET_3D_VALIDATE,
        }:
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

    def observe_near_field(self, observations):
        if self.odom_snapshot is None or self.t_odom_base is None:
            return
        association = reassociate_candidates(
            overview_odom_xyz_m=self.odom_snapshot.odom_xyz_m,
            t_odom_base_new=self.t_odom_base,
            candidate_base_xyz_m=(item.base_xyz for item in observations),
            max_distance_m=MAX_WORLD_REASSOCIATION_DISTANCE_M,
        )
        if association.status != ReassociationStatus.UNIQUE:
            if observations:
                self.get_logger().warning(association.status.value)
            return
        observation = observations[association.selected_index]
        if not self.near_lock.observe(observation):
            return
        if self.near_lock.state == SearchState.TARGET_3D_VALIDATE:
            self.r15_state = R15State.NEAR_FIELD_3D_VALIDATE
        if self.near_lock.state == SearchState.TARGET_LOCKED:
            self.publish_near_lock_once()

    def publish_near_lock_once(self):
        if self.near_snapshot is not None or self.near_lock.result is None:
            return
        result = self.near_lock.result
        self.near_snapshot = create_odom_target_snapshot(
            task_id=str(self.current_task_id),
            kind=result.kind,
            lock_stamp=self.now(),
            base_xyz_old_m=result.base_xyz_m,
            t_odom_base_at_lock=self.t_odom_base.copy(),
            confidence=result.confidence,
            bbox_xyxy=result.bbox_xyxy,
            rgb_stamp=result.rgb_stamp,
            depth_stamp=result.depth_stamp,
            joint_stamp=result.joint_stamp,
            sample_count=result.sample_count,
            position_std_m=result.position_std_m,
            max_jump_m=result.max_jump_m,
            odom_frame=self.odom_frame,
            base_frame=self.base_frame,
        )
        residual = float(
            np.linalg.norm(
                np.asarray(self.near_snapshot.odom_xyz_m)
                - np.asarray(self.odom_snapshot.odom_xyz_m)
            )
        )
        payload = self.near_snapshot.to_dict()
        payload.update(
            {
                "state": R15State.NEAR_FIELD_TARGET_LOCKED.value,
                # Preserve every measured coordinate frame in the formal
                # near-lock evidence.  The explicit near aliases prevent a
                # consumer from substituting the invalidated overview P_base.
                "P_camera_near": result.camera_xyz_m,
                "P_base_near": result.base_xyz_m,
                "P_odom_near": self.near_snapshot.odom_xyz_m,
                "overview_odom_xyz_m": self.odom_snapshot.odom_xyz_m,
                "overview_world_residual_m": residual,
                "arm_motion_allowed": False,
                "prediction_only": False,
            }
        )
        self.near_lock_pub.publish(
            String(data=json.dumps(payload, separators=(",", ":"), allow_nan=False))
        )
        self.r15_state = R15State.NEAR_FIELD_TARGET_LOCKED
        self.get_logger().info("NEAR_FIELD_3D_LOCK = PASS")
        self.get_logger().info(f"WORLD_TARGET_REASSOCIATION_ERROR_M = {residual:.6f}")
        self.get_logger().info("NO_ARM_COMMAND_DURING_R1_5 = PASS")

    def set_twist(self, linear, angular):
        self.des_lin = float(np.clip(linear, -self.max_lin, self.max_lin))
        self.des_ang = float(np.clip(angular, -self.max_ang, self.max_ang))

    def ramp_and_publish_twist(self, hard_stop=False):
        if hard_stop:
            self.des_lin = self.des_ang = 0.0
            self.cur_lin = self.cur_ang = 0.0
        else:
            # This node publishes intent only.  TTL, scan gating, acceleration,
            # and final /cmd_vel ownership belong to BaseCommandSupervisor.
            self.cur_lin = self.des_lin
            self.cur_ang = self.des_ang
        command = Twist()
        command.linear.x = self.cur_lin
        command.angular.z = self.cur_ang
        self.desired_vel_pub.publish(command)

    def follow_observation_route(self, observation, already_at_first=False):
        # On the first visit the robot is already at the freshly captured task
        # start view.  On later cycles, use its explicit safe return route.
        if already_at_first:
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

    def follow_current_route(self):
        observation = self.observations[self.search.index]
        already_there = self.search.index == 0 and self.search.visited_count == 0
        return self.follow_observation_route(observation, already_there)

    def reset_navigation(self):
        self.nav_idx = 0
        self.nav_mode = "turn"

    def publish_state(self):
        state = (
            self.r15_state.value
            if self.r15_state is not None
            else self.lock.state.value
        )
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
        self.get_logger().info("OVERVIEW_TARGET_LOCKED")
        payload = {
            "state": SearchState.TARGET_LOCKED.value,
            "task_id": self.current_task_id,
            "target_kind": result.kind,
            "confidence": result.confidence,
            "bbox_xyxy": result.bbox_xyxy,
            "rgb_stamp": result.rgb_stamp,
            "depth_stamp": result.depth_stamp,
            "joint_stamp": result.joint_stamp,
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
        if (
            self.current_task_id is None
            or self.t_odom_base is None
            or not self.odom_frame
        ):
            self.get_logger().error(
                "WORLD_TARGET_SNAPSHOT = FAIL: task id or odom transform/frame unavailable"
            )
        else:
            self.odom_snapshot = create_odom_target_snapshot(
                task_id=str(self.current_task_id),
                kind=result.kind,
                lock_stamp=self.now(),
                base_xyz_old_m=result.base_xyz_m,
                t_odom_base_at_lock=self.t_odom_base.copy(),
                confidence=result.confidence,
                bbox_xyxy=result.bbox_xyxy,
                rgb_stamp=result.rgb_stamp,
                depth_stamp=result.depth_stamp,
                joint_stamp=result.joint_stamp,
                sample_count=result.sample_count,
                position_std_m=result.position_std_m,
                max_jump_m=result.max_jump_m,
                odom_frame=self.odom_frame,
                base_frame=self.base_frame,
            )
            self.odom_snapshot_pub.publish(
                String(
                    data=json.dumps(
                        self.odom_snapshot.to_dict(),
                        separators=(",", ":"),
                        allow_nan=False,
                    )
                )
            )
            self.get_logger().info("WORLD_TARGET_SNAPSHOT = PASS")
            self.get_logger().info(
                f"R1_5_ODOM_XYZ_M = {list(self.odom_snapshot.odom_xyz_m)}"
            )
            self.r15_state = R15State.WORLD_TARGET_SNAPSHOT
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
        if self.r15_state is not None:
            self.tick_r15()
            return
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

    def tick_r15(self):
        if self.r15_state == R15State.WORLD_TARGET_SNAPSHOT:
            self.ramp_and_publish_twist(hard_stop=True)
            self.r15_state = R15State.SELECT_OBSERVATION_POINT
            return
        if self.r15_state == R15State.SELECT_OBSERVATION_POINT:
            target = self.odom_snapshot.odom_xyz_m
            medium_xy = aisle_aligned_observation_xy(
                target,
                observation_distance_m=NEAR_FIELD_OBSERVATION_DISTANCE_M,
            )
            medium_yaw = math.atan2(
                target[1] - medium_xy[1], target[0] - medium_xy[0]
            )
            medium_route = observation_route(self.base_xy, medium_xy)
            medium = ObservationPoint(
                "target_aligned_midrange",
                medium_route,
                medium_yaw,
                0.0,
                NEAR_FIELD_HEAD_PITCH,
            )
            # v2.1 recovered the fresh near detection by scanning the head at
            # the same safe standoff.  Keep the base fixed after the first
            # arrival: a failed view must neither creep closer nor return to a
            # far overview/aisle point.
            self.r15_observations = (
                medium,
                ObservationPoint(
                    "target_aligned_midrange_pan_pos",
                    (medium_xy,),
                    medium_yaw,
                    0.20,
                    NEAR_FIELD_HEAD_PITCH,
                ),
                ObservationPoint(
                    "target_aligned_midrange_pan_neg",
                    (medium_xy,),
                    medium_yaw,
                    -0.20,
                    NEAR_FIELD_HEAD_PITCH,
                ),
            )
            selected = ApproachPose(medium.name, medium.route[-1], medium.final_yaw)
            self.selected_approach = next(
                point for point in self.r15_observations if point.name == selected.name
            )
            self.tried_approaches.add(self.selected_approach.name)
            self.reset_navigation()
            self.r15_state = R15State.BASE_APPROACH
            self.ramp_and_publish_twist(hard_stop=True)
            self.get_logger().info(
                f"SELECT_OBSERVATION_POINT = {selected.name}; frame={self.odom_frame}; "
                f"xy={list(selected.xy_m)}"
            )
            return
        if self.r15_state == R15State.BASE_APPROACH:
            if self.follow_observation_route(self.selected_approach):
                self.ramp_and_publish_twist(hard_stop=True)
                if (
                    self.selected_approach.head_yaw is not None
                    and self.selected_approach.head_pitch is not None
                ):
                    self.head_pub.publish(
                        Float64MultiArray(
                            data=[
                                self.selected_approach.head_yaw,
                                NEAR_FIELD_HEAD_PITCH,
                            ]
                        )
                    )
                self.base_settle.reset()
                self.base_settled = False
                self.r15_state = R15State.BASE_SETTLE
                return
            if (
                self.odom_snapshot.old_base_lock_valid
                and (abs(self.des_lin) > 1e-9 or abs(self.des_ang) > 1e-9)
            ):
                self.odom_snapshot = self.odom_snapshot.invalidate_old_base_lock(
                    "BASE_MOVED_AFTER_OVERVIEW_LOCK"
                )
                self.odom_snapshot_pub.publish(
                    String(
                        data=json.dumps(
                            self.odom_snapshot.to_dict(),
                            separators=(",", ":"),
                            allow_nan=False,
                        )
                    )
                )
                self.get_logger().info("OLD_BASE_LOCK_INVALIDATED")
                self.get_logger().info("reason = BASE_MOVED_AFTER_OVERVIEW_LOCK")
            self.ramp_and_publish_twist()
            return
        if self.r15_state == R15State.BASE_SETTLE:
            self.ramp_and_publish_twist(hard_stop=True)
            if self.base_settled:
                self.near_lock.set_target(self.lock.target_kind)
                self.near_search_started_at = self.now()
                self.r15_state = R15State.NEAR_FIELD_SEARCH
                self.get_logger().info("BASE_SETTLE = PASS; NEAR_FIELD_SEARCH")
            return
        if self.r15_state in {
            R15State.NEAR_FIELD_SEARCH,
            R15State.NEAR_FIELD_3D_VALIDATE,
            R15State.NEAR_FIELD_TARGET_LOCKED,
            R15State.NEAR_FIELD_RELOCK_FAILED,
        }:
            self.ramp_and_publish_twist(hard_stop=True)
            if (
                self.r15_state
                in {R15State.NEAR_FIELD_SEARCH, R15State.NEAR_FIELD_3D_VALIDATE}
                and self.near_search_started_at is not None
                and self.now() - self.near_search_started_at >= NEAR_FIELD_SEARCH_TIMEOUT_S
            ):
                remaining = tuple(
                    point
                    for point in self.r15_observations
                    if point.name not in self.tried_approaches
                )
                if remaining:
                    self.selected_approach = min(
                        remaining,
                        key=lambda point: float(
                            np.linalg.norm(
                                np.asarray(point.route[-1])
                                - np.asarray(self.odom_snapshot.odom_xyz_m[:2])
                            )
                        ),
                    )
                    self.tried_approaches.add(self.selected_approach.name)
                    self.reset_navigation()
                    self.near_search_started_at = None
                    self.r15_state = R15State.BASE_APPROACH
                    self.get_logger().warning(
                        "TARGET_REACQUISITION_FAILED at previous head view; "
                        f"switching to {self.selected_approach.name}; base remains "
                        "at the same validated standoff"
                    )
                else:
                    self.r15_state = R15State.NEAR_FIELD_RELOCK_FAILED
                    self.get_logger().error(
                        "TARGET_REACQUISITION_FAILED: safe head scan exhausted; "
                        "base holds at the midrange observation point"
                    )

    def destroy_node(self):
        try:
            self.ramp_and_publish_twist(hard_stop=True)
        finally:
            return super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--resume-evidence",
        type=Path,
        help="same-task R1.5 runtime evidence used only for odom search guidance",
    )
    args = parser.parse_args()
    resume_guidance = None
    if args.resume_evidence is not None:
        with args.resume_evidence.open("r", encoding="utf-8") as stream:
            resume_guidance = odom_search_guidance_from_runtime_evidence(
                json.load(stream)
            )
    rclpy.init()
    node = RandomTargetSearchNode(resume_guidance=resume_guidance)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
