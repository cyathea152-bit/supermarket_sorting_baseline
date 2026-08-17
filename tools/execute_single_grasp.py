#!/usr/bin/env python3
"""Execute one prevalidated right-arm grasp while the supervised base is zero."""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

from common.right_arm_grasp import GraspGeometry, plan_right_arm_grasp
from common.target_snapshot import transform_point
from kinematics.mmk2_kdl import MMK2Kdl
from perception.target_selector import current_task_target


RIGHT_JOINT_NAMES = tuple(f"right_arm_joint{index}" for index in range(1, 7))
RIGHT_GRIPPER_NAME = "right_arm_eef_gripper_joint"

# The public odometry includes small reaction velocities when an arm starts to
# move.  Admission remains strict, while execution uses pose drift plus a
# sustained high-velocity gate so a single physics impulse cannot masquerade
# as commanded base motion.
START_BASE_LINEAR_MPS = 0.01
START_BASE_ANGULAR_RADPS = 0.02
EMERGENCY_BASE_LINEAR_MPS = 0.08
EMERGENCY_BASE_ANGULAR_RADPS = 0.30
EMERGENCY_BASE_MOTION_S = 0.20
MAX_BASE_TRANSLATION_M = 0.012
MAX_BASE_YAW_RAD = 0.020


class SingleGraspExecutor(Node):
    def __init__(self, lock_payload, output_path):
        super().__init__("v3_single_item_grasp")
        self.lock = lock_payload
        self.output_path = output_path
        self.geometry = GraspGeometry()
        self.kdl = MMK2Kdl(iteration=1)
        self.joints = None
        self.slide = None
        self.gripper = None
        self.t_odom_base = None
        self.base_still = False
        self.still_started_at = None
        self.base_reference = None
        self.emergency_motion_started_at = None
        self.base_linear_mps = float("inf")
        self.base_angular_radps = float("inf")
        self.current_task = None
        self.plan = None
        self.state = "WAIT_INPUT"
        self.state_started_at = self.now()
        self.stable_started_at = None
        self.command_joints = None
        self.command_gripper = None
        self.target_joints = None
        self.preclose_index = 0
        self.postclose_index = 0
        self.open_feedback = None
        self.close_feedback = None
        self.done = False
        self.failed_reason = None
        self.failure_hold_until = None
        self.max_joint_speed = 0.18
        self.max_postclose_joint_speed = 0.12
        self.max_gripper_speed = 0.70
        self.dt = 1.0 / 30.0

        task_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.desired_vel_pub = self.create_publisher(
            Twist, "/baseline/cmd_vel_desired", 5
        )
        self.right_arm_pub = self.create_publisher(
            Float64MultiArray,
            "/right_arm_forward_position_controller/commands",
            5,
        )
        self.spine_pub = self.create_publisher(
            Float64MultiArray, "/spine_forward_position_controller/commands", 5
        )
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 10)
        self.create_subscription(
            Odometry, "/slamware_ros_sdk_server_node/odom", self.odom_cb, 10
        )
        self.create_subscription(
            String, "/supermarket_sorting/task", self.task_cb, task_qos
        )
        self.timer = self.create_timer(self.dt, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def joint_cb(self, message):
        positions = {
            name: float(value) for name, value in zip(message.name, message.position)
        }
        required = ("slide_joint", *RIGHT_JOINT_NAMES, RIGHT_GRIPPER_NAME)
        if any(name not in positions for name in required):
            return
        values = np.asarray([positions[name] for name in required], dtype=float)
        if not np.all(np.isfinite(values)):
            return
        self.slide = float(values[0])
        self.joints = values[1:7]
        self.gripper = float(values[7])

    def odom_cb(self, message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        rotation = Rotation.from_quat((q.x, q.y, q.z, q.w))
        transform = np.eye(4)
        transform[:3, :3] = rotation.as_matrix()
        transform[:3, 3] = (p.x, p.y, p.z)
        self.t_odom_base = transform
        twist = message.twist.twist
        self.base_linear_mps = float(
            np.linalg.norm((twist.linear.x, twist.linear.y, twist.linear.z))
        )
        self.base_angular_radps = float(
            np.linalg.norm((twist.angular.x, twist.angular.y, twist.angular.z))
        )
        self.base_still = (
            self.base_linear_mps <= START_BASE_LINEAR_MPS
            and self.base_angular_radps <= START_BASE_ANGULAR_RADPS
        )

    def task_cb(self, message):
        try:
            self.current_task = current_task_target(message.data)
        except ValueError:
            self.current_task = None

    def task_matches(self):
        return (
            self.current_task is not None
            and self.current_task.task_id == self.lock["task_id"]
            and self.current_task.kind == self.lock["kind"]
        )

    def transition(self, state):
        self.state = state
        self.state_started_at = self.now()
        self.stable_started_at = None
        self.get_logger().info(f"SINGLE_GRASP_STATE = {state}")

    def fail(self, reason):
        if self.failed_reason is None:
            self.failed_reason = str(reason)
            self.get_logger().error(f"SINGLE_GRASP_ABORT = {self.failed_reason}")
            # A position controller retains its last command after the ROS
            # publisher disappears.  Latch the measured posture first so the
            # simulator stops where the safety gate fired instead of finishing
            # the last ramp after this process exits.
            if self.joints is not None:
                self.command_joints = self.joints.copy()
                self.target_joints = self.joints.copy()
            if self.command_gripper is not None and self.state in {
                "CLOSE",
                "LIFT",
                "CARRY_RETRACT",
                "HOLD_PENDING_VISUAL_VERIFICATION",
            }:
                self.command_gripper = self.geometry.close_position
            self.failure_hold_until = self.now() + 1.0
        self.state = "FAILED_HOLD"

    def publish_commands(self):
        self.desired_vel_pub.publish(Twist())
        if self.plan is None or self.command_joints is None:
            return
        self.spine_pub.publish(
            Float64MultiArray(data=[float(self.plan.slide_position_m)])
        )
        self.right_arm_pub.publish(
            Float64MultiArray(
                data=[*map(float, self.command_joints), float(self.command_gripper)]
            )
        )

    def ramp_commands(self):
        if self.target_joints is not None:
            speed = (
                self.max_postclose_joint_speed
                if self.state in {"LIFT", "CARRY_RETRACT"}
                else self.max_joint_speed
            )
            step = speed * self.dt
            delta = np.asarray(self.target_joints) - self.command_joints
            self.command_joints += np.clip(delta, -step, step)
        if self.command_gripper is not None:
            target = (
                self.geometry.close_position
                if self.state
                in {"CLOSE", "LIFT", "CARRY_RETRACT", "HOLD_PENDING_VISUAL_VERIFICATION"}
                else self.geometry.open_position
            )
            step = self.max_gripper_speed * self.dt
            self.command_gripper += float(
                np.clip(target - self.command_gripper, -step, step)
            )

    def joint_target_reached(self):
        if self.target_joints is None or self.joints is None:
            return False
        reached = float(np.max(np.abs(self.joints - self.target_joints))) <= 0.04
        if not reached:
            self.stable_started_at = None
            return False
        if self.stable_started_at is None:
            self.stable_started_at = self.now()
            return False
        return self.now() - self.stable_started_at >= 0.35

    def set_waypoint(self, waypoint):
        self.target_joints = np.asarray(waypoint.joints_rad, dtype=float)
        self.stable_started_at = None

    def base_pose_drift(self):
        if self.base_reference is None or self.t_odom_base is None:
            return float("inf"), float("inf")
        translation = float(
            np.linalg.norm(
                self.t_odom_base[:2, 3] - self.base_reference[:2, 3]
            )
        )
        relative_rotation = (
            self.base_reference[:3, :3].T @ self.t_odom_base[:3, :3]
        )
        yaw = abs(
            float(
                np.arctan2(relative_rotation[1, 0], relative_rotation[0, 0])
            )
        )
        return translation, yaw

    def execution_base_is_safe(self):
        translation, yaw = self.base_pose_drift()
        if translation > MAX_BASE_TRANSLATION_M or yaw > MAX_BASE_YAW_RAD:
            self.fail(
                "BASE_POSE_DRIFT_DURING_MANIPULATION:"
                f"translation={translation:.4f}:yaw={yaw:.4f}"
            )
            return False

        emergency_motion = (
            self.base_linear_mps > EMERGENCY_BASE_LINEAR_MPS
            or self.base_angular_radps > EMERGENCY_BASE_ANGULAR_RADPS
        )
        if not emergency_motion:
            self.emergency_motion_started_at = None
            return True
        if self.emergency_motion_started_at is None:
            self.emergency_motion_started_at = self.now()
        if self.now() - self.emergency_motion_started_at >= EMERGENCY_BASE_MOTION_S:
            self.fail(
                "SUSTAINED_BASE_VELOCITY_DURING_MANIPULATION:"
                f"linear={self.base_linear_mps:.4f}:"
                f"angular={self.base_angular_radps:.4f}"
            )
        # Freeze the arm ramp while a high-velocity impulse is being assessed.
        return False

    def plan_once(self):
        age = self.now() - float(self.lock["rgb_stamp"])
        if age < 0.0 or age > 8.0:
            raise ValueError(f"CLOSE_LOCK_STALE:{age:.3f}")
        predicted_base = np.asarray(
            transform_point(np.linalg.inv(self.t_odom_base), self.lock["P_odom_close"])
        )
        measured_base = np.asarray(self.lock["P_base_close"], dtype=float)
        consistency = float(np.linalg.norm(predicted_base - measured_base))
        if consistency > 0.025:
            raise ValueError(f"BASE_MOVED_AFTER_CLOSE_LOCK:{consistency:.4f}")
        self.plan = plan_right_arm_grasp(
            measured_base,
            slide_position_m=self.slide,
            current_arm_joints_rad=self.joints,
            geometry=self.geometry,
            kdl=self.kdl,
        )
        self.command_joints = self.joints.copy()
        self.command_gripper = float(self.gripper)
        self.target_joints = self.joints.copy()
        self.base_reference = self.t_odom_base.copy()
        self.get_logger().info(
            f"FULL_GRASP_IK_DRY_RUN = PASS; waypoints={len(self.plan.all_waypoints)}"
        )

    def finish(self):
        waypoint = self.plan.postclose_waypoints[-1]
        _, ee = self.kdl.forward_kinematics(
            np.r_[self.slide, self.joints], index="right"
        )
        expected_object_base = np.asarray(ee[:3, 3]) + (
            ee[:3, :3] @ np.asarray((0.0, 0.010, -0.023))
        )
        expected_object_odom = transform_point(
            self.t_odom_base, expected_object_base
        )
        payload = {
            "state": "GRASP_LIFT_HOLD",
            "task_id": self.lock["task_id"],
            "kind": self.lock["kind"],
            "close_lock_rgb_stamp": self.lock["rgb_stamp"],
            "close_lock_base_xyz_m": self.lock["P_base_close"],
            "plan_object_center_base_m": self.plan.object_center_base_m,
            "plan_waypoints": [
                {
                    "name": item.name,
                    "ee_xyz_m": item.ee_xyz_m,
                    "joints_rad": item.joints_rad,
                    "fk_position_error_m": item.position_error_m,
                    "fk_rotation_error_rad": item.rotation_error_rad,
                }
                for item in self.plan.all_waypoints
            ],
            "measured_slide_m": self.slide,
            "measured_right_arm_joints_rad": tuple(map(float, self.joints)),
            "measured_gripper_open": self.open_feedback,
            "measured_gripper_after_close": self.close_feedback,
            "measured_ee_base_xyz_m": tuple(map(float, ee[:3, 3])),
            "expected_carried_object_base_xyz_m": tuple(map(float, expected_object_base)),
            "expected_carried_object_odom_xyz_m": expected_object_odom,
            "joint_fk_hold": True,
            "base_stationary": True,
            "vision_carry_verification": "PENDING",
            "grasp_confirmed": False,
        }
        with self.output_path.open("w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2, allow_nan=False)
            stream.write("\n")
        self.done = True
        self.transition("HOLD_PENDING_VISUAL_VERIFICATION")
        self.get_logger().info(
            f"ARM_LIFT_HOLD = PASS; final_waypoint={waypoint.name}; "
            "GRASP_CONFIRMED remains false pending public RGB-D carry evidence"
        )

    def tick(self):
        self.publish_commands()
        if self.done or self.failed_reason is not None:
            return
        if not self.task_matches() and self.current_task is not None:
            self.fail("TASK_CHANGED")
            return
        if self.state == "WAIT_INPUT":
            if not self.base_still:
                self.still_started_at = None
                return
            if self.still_started_at is None:
                self.still_started_at = self.now()
        elif not self.execution_base_is_safe():
            return

        if self.state == "WAIT_INPUT":
            if (
                self.joints is None
                or self.t_odom_base is None
                or not self.task_matches()
                or self.now() - self.still_started_at < 0.75
            ):
                return
            try:
                self.plan_once()
            except ValueError as exc:
                self.fail(exc)
                return
            self.transition("OPEN")

        self.ramp_commands()
        if self.now() - self.state_started_at > 22.0:
            self.fail(f"STATE_TIMEOUT:{self.state}")
            return

        if self.state == "OPEN":
            if self.gripper >= 0.90 and self.command_gripper >= 0.98:
                self.open_feedback = float(self.gripper)
                self.set_waypoint(self.plan.preclose_waypoints[0])
                self.transition("PREGRASP")
        elif self.state == "PREGRASP":
            if self.joint_target_reached():
                self.preclose_index = 1
                self.set_waypoint(self.plan.preclose_waypoints[self.preclose_index])
                self.transition("FEED")
        elif self.state == "FEED":
            if self.joint_target_reached():
                self.preclose_index += 1
                if self.preclose_index >= len(self.plan.preclose_waypoints):
                    self.target_joints = self.joints.copy()
                    self.transition("CLOSE")
                else:
                    self.set_waypoint(
                        self.plan.preclose_waypoints[self.preclose_index]
                    )
        elif self.state == "CLOSE":
            close_motion = self.open_feedback - self.gripper
            command_ready = self.command_gripper <= self.geometry.close_position + 0.02
            if command_ready and close_motion >= 0.55 and self.now() - self.state_started_at >= 1.5:
                self.close_feedback = float(self.gripper)
                self.set_waypoint(self.plan.postclose_waypoints[0])
                self.transition("LIFT")
        elif self.state == "LIFT":
            if self.joint_target_reached():
                self.set_waypoint(self.plan.postclose_waypoints[1])
                self.transition("CARRY_RETRACT")
        elif self.state == "CARRY_RETRACT" and self.joint_target_reached():
            self.finish()

    def publish_shutdown_zero(self):
        zero = Twist()
        for _ in range(10):
            self.desired_vel_pub.publish(zero)

    def destroy_node(self):
        self.publish_shutdown_zero()
        return super().destroy_node()


def load_close_lock(path):
    with path.open("r", encoding="utf-8") as stream:
        payload = json.load(stream)
    required = (
        "task_id",
        "kind",
        "P_base_close",
        "P_odom_close",
        "rgb_stamp",
        "sample_count",
    )
    if not isinstance(payload, dict) or any(key not in payload for key in required):
        raise ValueError("close lock evidence is incomplete")
    if (
        payload.get("state") != "CLOSE_RANGE_ANCHORED_3D_LOCKED"
        or payload["sample_count"] < 5
        or not payload.get("manipulation_allowed", False)
    ):
        raise ValueError("close lock is not admitted for manipulation")
    return payload


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("close_lock", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--timeout", type=float, default=100.0)
    args = parser.parse_args()
    if args.timeout <= 0.0:
        parser.error("timeout must be positive")
    payload = load_close_lock(args.close_lock)
    rclpy.init()
    node = SingleGraspExecutor(payload, args.output)
    deadline = time.monotonic() + args.timeout
    try:
        while (
            rclpy.ok()
            and not node.done
            and (
                node.failed_reason is None
                or node.now() < node.failure_hold_until
            )
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if node.failed_reason is not None:
        raise RuntimeError(node.failed_reason)
    if not node.done:
        raise TimeoutError(f"grasp executor timed out in state {node.state}")


if __name__ == "__main__":
    main()
