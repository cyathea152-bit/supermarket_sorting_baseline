#!/usr/bin/env python3
"""Validate kele-to-slot association from public Detection and ArUco topics."""

from __future__ import annotations

import argparse
from collections import deque
import json
from pathlib import Path
import sys
import time

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

from rclpy.executors import ExternalShutdownException
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray

from core.perception import MarkerObservation, ObjectPose
from semantic_map import SlotAssociation, aruco_id_to_slot
from tools.validate_live_grasp_ik import make_live_grasp_projector


class LiveSlotAssociationNode(Node):
    def __init__(self, *, minimum_frames: int) -> None:
        super().__init__("m46_live_slot_association")
        self.projector = make_live_grasp_projector()
        self.association = SlotAssociation(min_frames=minimum_frames, max_sample_age_sec=1.0)
        self.markers = deque(maxlen=200)
        self.result = None
        self.projection_history = []
        self.create_subscription(String, "/baseline/aruco_observations", self.marker_cb, 10)
        self.create_subscription(Detection3DArray, "/kele/detections", self.detection_cb, 10)

    @staticmethod
    def stamp_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def marker_cb(self, msg: String) -> None:
        payload = json.loads(msg.data)
        timestamp = float(payload["timestamp"])
        world = payload["world_pose"]
        marker_id = int(payload["marker_id"])
        pose = ObjectPose(*map(float, world), "world", timestamp, float(payload["confidence"]))
        self.markers.append(MarkerObservation(marker_id, pose, timestamp))

    def detection_cb(self, msg: Detection3DArray) -> None:
        timestamp = self.stamp_sec(msg.header.stamp)
        fresh_markers = tuple(marker for marker in self.markers if abs(timestamp - marker.timestamp) <= 0.12)
        for detection in msg.detections:
            if not detection.results:
                continue
            hypothesis = detection.results[0]
            if hypothesis.hypothesis.class_id != "kele":
                continue
            position = hypothesis.pose.pose.position
            confidence = float(hypothesis.hypothesis.score)
            pose = ObjectPose(position.x, position.y, position.z, "world", timestamp, confidence)
            projection = self.projector.project(pose, fresh_markers)
            self.projection_history.append({
                "timestamp": timestamp,
                "object_world_pose": [pose.x, pose.y, pose.z],
                "valid": projection.valid,
                "reason": projection.reason,
                "distance_m": projection.distance_m,
                "timestamp_skew_sec": projection.timestamp_skew_sec,
                "marker_id": None if projection.marker is None else projection.marker.marker_id,
            })
            if not projection.valid:
                continue
            slot = aruco_id_to_slot(projection.marker.marker_id)
            result = self.association.observe(slot, "kele", pose, timestamp=timestamp, confidence=confidence)
            if result.graspable:
                self.result = {
                    "kind": "kele",
                    "aruco_id": slot.aruco_id,
                    "slot": slot.slot_key,
                    "object_world_pose": [result.pose.x, result.pose.y, result.pose.z],
                    "sample_count": result.sample_count,
                    "confidence": result.confidence,
                    "status": result.status.value,
                    "reason": result.reason,
                    "latest_projection_distance_m": projection.distance_m,
                    "latest_timestamp_skew_sec": projection.timestamp_skew_sec,
                }
                return


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--minimum-frames", type=int, default=5)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = LiveSlotAssociationNode(minimum_frames=args.minimum_frames)
    deadline = time.monotonic() + args.timeout
    try:
        while node.result is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    payload = {
        "graspable": node.result is not None,
        "result": node.result,
        "maximum_slot_projection_distance_m": node.projector.maximum_distance_m,
        "projection_history": node.projection_history[-100:],
    }
    args.output.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    node.destroy_node()
    rclpy.shutdown()
    if node.result is None:
        raise SystemExit("LIVE_SLOT_ASSOCIATION_NOT_GRASPABLE")


if __name__ == "__main__":
    main()
