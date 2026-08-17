#!/usr/bin/env python3
"""Run the M3 data path against live official ROS topics without commanding motion."""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
from std_msgs.msg import String

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

from core.perception import (  # noqa: E402
    BoundingBox,
    CameraIntrinsics,
    Detection,
    ObjectPose,
    ObjectPoseEstimator,
)
from core.task import TaskManager  # noqa: E402
from kinematics.mmk2_fk import MMK2FK  # noqa: E402
from navigation import NavigationManager, SearchBehavior  # noqa: E402
from navigation.a_star import AStarPlanner  # noqa: E402
from navigation.costmap import CostmapConfig, Pose2D, RollingLocalCostmap  # noqa: E402
from perception.yolo_backend import YoloBackend  # noqa: E402
from semantic_map import SemanticMap  # noqa: E402


def _stamp_seconds(message: Image) -> float:
    return float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9


class M3OfficialValidator(Node):
    """Observe live data and print one machine-readable end-to-end result."""

    def __init__(self, weights: Path, confidence: float) -> None:
        super().__init__("m3_official_validator")
        self.bridge = CvBridge()
        self.detector = YoloBackend(weights, confidence=confidence, device="auto")
        self.estimator = ObjectPoseEstimator()
        self.task_manager = TaskManager()
        self.semantic_map = SemanticMap()
        self.search = SearchBehavior(approach_distance_m=0.60)
        self.costmap = RollingLocalCostmap(
            CostmapConfig(width=8.0, height=8.0, obstacle_ttl_sec=2.0)
        )
        self.navigator = NavigationManager(AStarPlanner(), self.costmap)
        self.fk = MMK2FK()

        self.camera_info: CameraInfo | None = None
        self.depth: Image | None = None
        self.odom: Odometry | None = None
        self.scan: LaserScan | None = None
        self.slide = 0.0
        self.head = [0.0, 0.0]
        self.task_received = False
        self.scan_received = False
        self.finished = False
        self.last_inference = 0.0
        self.started = time.monotonic()

        task_qos = QoSProfile(depth=1)
        task_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(String, "/supermarket_sorting/task", self._task_cb, task_qos)
        self.create_subscription(
            CameraInfo, "/head_camera/color/camera_info", self._camera_info_cb, 10
        )
        self.create_subscription(
            Image, "/head_camera/aligned_depth_to_color/image_raw", self._depth_cb, 10
        )
        self.create_subscription(Image, "/head_camera/color/image_raw", self._rgb_cb, 10)
        self.create_subscription(
            Odometry, "/slamware_ros_sdk_server_node/odom", self._odom_cb, 10
        )
        self.create_subscription(
            LaserScan, "/slamware_ros_sdk_server_node/scan", self._scan_cb, 10
        )
        self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 10)

    def _task_cb(self, message: String) -> None:
        if self.task_received:
            return
        task = self.task_manager.load_message(message.data)
        target = self.task_manager.start()
        self.task_received = target is not None
        self.get_logger().info(
            f"TaskManager loaded task={task.task_id} target={target.kind if target else None}"
        )

    def _camera_info_cb(self, message: CameraInfo) -> None:
        self.camera_info = message

    def _depth_cb(self, message: Image) -> None:
        self.depth = message

    def _odom_cb(self, message: Odometry) -> None:
        self.odom = message

    def _scan_cb(self, message: LaserScan) -> None:
        self.scan = message
        self.scan_received = True

    def _joint_state_cb(self, message: JointState) -> None:
        positions = {
            name: message.position[index]
            for index, name in enumerate(message.name)
            if index < len(message.position)
        }
        self.slide = float(positions.get("slide_joint", self.slide))
        self.head = [
            float(positions.get("head_yaw_joint", self.head[0])),
            float(positions.get("head_pitch_joint", self.head[1])),
        ]

    def _rgb_cb(self, message: Image) -> None:
        if self.finished or not self._ready():
            return
        now = time.monotonic()
        if now - self.last_inference < 0.75:
            return
        self.last_inference = now
        rgb = self.bridge.imgmsg_to_cv2(message, "bgr8")
        raw_detections = self.detector.detect(rgb)
        if not raw_detections:
            return
        depth = self.bridge.imgmsg_to_cv2(self.depth)
        for raw in raw_detections:
            result = self._validate_detection(raw, depth, message)
            if result is not None:
                print(
                    "M3_OFFICIAL_VALIDATION="
                    + json.dumps(result, ensure_ascii=False, sort_keys=True),
                    flush=True,
                )
                self.finished = True
                return

    def _ready(self) -> bool:
        return all(
            (
                self.task_received,
                self.camera_info is not None,
                self.depth is not None,
                self.odom is not None,
                self.scan is not None,
            )
        )

    def _validate_detection(
        self, raw: dict, depth: np.ndarray, image_message: Image
    ) -> dict | None:
        half_width = float(raw["w"]) / 2.0
        half_height = float(raw["h"]) / 2.0
        bbox = BoundingBox(
            max(0.0, float(raw["x"]) - half_width),
            max(0.0, float(raw["y"]) - half_height),
            min(float(image_message.width), float(raw["x"]) + half_width),
            min(float(image_message.height), float(raw["y"]) + half_height),
        )
        camera_frame = self.camera_info.header.frame_id or image_message.header.frame_id
        intrinsics = CameraIntrinsics(
            fx=float(self.camera_info.k[0]),
            fy=float(self.camera_info.k[4]),
            cx=float(self.camera_info.k[2]),
            cy=float(self.camera_info.k[5]),
            frame_id=camera_frame,
        )
        timestamp = _stamp_seconds(image_message)
        pose_result = self.estimator.estimate(
            bbox,
            depth,
            intrinsics,
            timestamp=timestamp,
            detection_confidence=float(raw["conf"]),
        )
        if not pose_result.success:
            return None
        transform = self._camera_to_world()
        if transform is None:
            return None
        camera_point = pose_result.pose
        world_point = transform @ np.array(
            [camera_point.x, camera_point.y, camera_point.z, 1.0], dtype=float
        )
        world_pose = ObjectPose(
            x=float(world_point[0]),
            y=float(world_point[1]),
            z=float(world_point[2]),
            frame_id="world",
            timestamp=timestamp,
            confidence=pose_result.pose.confidence,
        )
        detection = Detection(
            class_name=str(raw["class"]),
            confidence=float(raw["conf"]),
            bbox=bbox,
            timestamp=timestamp,
            camera_frame=camera_frame,
            position_3d=world_pose,
            source="yolo_live_official",
        )
        update = self.semantic_map.update_detection(detection)
        robot_pose = self._robot_pose()
        self.costmap.update_scan(self.scan, robot_pose, timestamp)
        search_result = self.search.generate(
            detection.class_name, self.semantic_map, robot_pose
        )
        if not update.success or not search_result.success:
            return None
        goal = search_result.goals[0]
        plan = self.navigator.plan_to_search_goal(goal, robot_pose)
        target = self.task_manager.current_target
        return {
            "bbox": [bbox.x_min, bbox.y_min, bbox.x_max, bbox.y_max],
            "class_name": detection.class_name,
            "confidence": detection.confidence,
            "depth_valid_samples": pose_result.valid_depth_samples,
            "lidar_received": self.scan_received,
            "navigation_manager_called": True,
            "object_instance": update.instance.instance_id,
            "object_pose_world": [world_pose.x, world_pose.y, world_pose.z],
            "plan_reason": plan.reason,
            "plan_success": plan.success,
            "search_goal": [goal.goal_pose.x, goal.goal_pose.y, goal.goal_pose.yaw],
            "search_reason": search_result.reason,
            "task_id": self.task_manager.task.task_id,
            "target_kind": target.kind if target is not None else None,
            "target_status": target.status.value if target is not None else None,
        }

    def _camera_to_world(self) -> np.ndarray | None:
        if self.odom is None:
            return None
        position = self.odom.pose.pose.position
        orientation = self.odom.pose.pose.orientation
        self.fk.set_base_pose(
            [position.x, position.y, position.z],
            [orientation.w, orientation.x, orientation.y, orientation.z],
        )
        self.fk.set_slide_joint(self.slide)
        self.fk.set_head_joints(self.head)
        camera_position, camera_quaternion = self.fk.get_head_camera_pose()
        transform = np.eye(4)
        transform[:3, 3] = camera_position
        transform[:3, :3] = Rotation.from_quat(
            camera_quaternion[[1, 2, 3, 0]]
        ).as_matrix()
        return transform

    def _robot_pose(self) -> Pose2D:
        position = self.odom.pose.pose.position
        orientation = self.odom.pose.pose.orientation
        sin_yaw = 2.0 * (
            orientation.w * orientation.z + orientation.x * orientation.y
        )
        cos_yaw = 1.0 - 2.0 * (
            orientation.y * orientation.y + orientation.z * orientation.z
        )
        return Pose2D(position.x, position.y, math.atan2(sin_yaw, cos_yaw))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", type=Path, default=BASELINE_ROOT / "weights/kele.pt")
    parser.add_argument("--confidence", type=float, default=0.65)
    parser.add_argument("--timeout-sec", type=float, default=180.0)
    args = parser.parse_args()

    rclpy.init()
    node = M3OfficialValidator(args.weights, args.confidence)
    deadline = time.monotonic() + args.timeout_sec
    try:
        while rclpy.ok() and not node.finished and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        finished = node.finished
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not finished:
        print("M3_OFFICIAL_VALIDATION_TIMEOUT", flush=True)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
