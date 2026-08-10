#!/usr/bin/env python3
"""Return the live right arm to its neutral pose under manipulation lock."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray


class SafeArmReturnNode(Node):
    def __init__(self) -> None:
        super().__init__("m46_safe_arm_return")
        self.lock_publisher = self.create_publisher(Bool, "/baseline/manipulation_lock", 10)
        self.spine_publisher = self.create_publisher(
            Float64MultiArray, "/spine_forward_position_controller/commands", 5
        )
        self.arm_publisher = self.create_publisher(
            Float64MultiArray, "/right_arm_forward_position_controller/commands", 5
        )
        self.head_publisher = self.create_publisher(
            Float64MultiArray, "/head_forward_position_controller/commands", 5
        )
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 10)
        self.create_timer(0.02, self.tick)
        self.positions = None
        self.arm_command = None
        self.slide_command = None
        self.gripper_command = None
        self.phase = "WAIT_STATE"
        self.finished = False

    def joint_cb(self, message: JointState) -> None:
        self.positions = {
            name: float(message.position[index])
            for index, name in enumerate(message.name)
            if index < len(message.position)
        }

    def initialize(self) -> bool:
        if self.positions is None:
            return False
        self.arm_command = np.asarray([
            self.positions[f"right_arm_joint{index}"] for index in range(1, 7)
        ])
        self.slide_command = self.positions["slide_joint"]
        self.gripper_command = self.positions["right_arm_eef_gripper_joint"]
        self.phase = "ARM_RETURN"
        self.get_logger().info("safe arm return phase=ARM_RETURN")
        return True

    def tick(self) -> None:
        self.lock_publisher.publish(Bool(data=True))
        self.head_publisher.publish(Float64MultiArray(data=[0.0, -0.2]))
        if self.finished or (self.arm_command is None and not self.initialize()):
            return
        arm_target = np.zeros(6)
        self.arm_command += np.clip(arm_target - self.arm_command, -0.01, 0.01)
        self.gripper_command += float(np.clip(1.0 - self.gripper_command, -0.02, 0.02))
        if self.phase == "SPINE_RETURN":
            self.slide_command += float(np.clip(-self.slide_command, -0.002, 0.002))
        self.spine_publisher.publish(Float64MultiArray(data=[self.slide_command]))
        self.arm_publisher.publish(Float64MultiArray(
            data=[float(value) for value in self.arm_command] + [self.gripper_command]
        ))
        if self.positions is None:
            return
        measured_arm = np.asarray([
            self.positions[f"right_arm_joint{index}"] for index in range(1, 7)
        ])
        gripper_error = abs(self.positions["right_arm_eef_gripper_joint"] - 1.0)
        if self.phase == "ARM_RETURN":
            if float(np.max(np.abs(measured_arm))) < 0.055 and gripper_error < 0.06:
                self.phase = "SPINE_RETURN"
                self.get_logger().info("safe arm return phase=SPINE_RETURN")
        elif self.phase == "SPINE_RETURN" and abs(self.positions["slide_joint"]) < 0.02:
            self.finished = True
            self.phase = "DONE"
            self.get_logger().info("safe arm return complete")

    def result(self, reason: str) -> dict:
        return {
            "returned": self.finished,
            "phase": self.phase,
            "reason": reason,
            "manipulation_lock_published": True,
            "base_desired_command_published": False,
            "final_joint_positions": self.positions,
        }

    def release_lock(self) -> None:
        self.lock_publisher.publish(Bool(data=False))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=90.0)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = SafeArmReturnNode()
    deadline = time.monotonic() + args.timeout
    while not node.finished and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    reason = "SAFE_ARM_RETURNED" if node.finished else "SAFE_ARM_RETURN_TIMEOUT"
    args.output.write_text(json.dumps(node.result(reason), indent=2), encoding="utf-8")
    for _ in range(5):
        node.tick()
        rclpy.spin_once(node, timeout_sec=0.02)
    for _ in range(5):
        node.release_lock()
        rclpy.spin_once(node, timeout_sec=0.02)
    node.destroy_node()
    rclpy.shutdown()
    if not node.finished:
        raise SystemExit(reason)


if __name__ == "__main__":
    main()
