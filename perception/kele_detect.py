#!/usr/bin/env python3
"""
kele perception node for the Supermarket Sorting task.

Mirrors the reference material_detection_client/yolo_detect.py architecture
but is specialised for the kele bottle and outputs poses in the WORLD frame
(the client consumes world-frame targets directly via arm_to()).

Pipeline
--------
  /head_camera/color/image_raw            (RGB,  bgr8 / rgb8)
  /head_camera/aligned_depth_to_color/... (depth, mono16 in mm)
  /head_camera/color/camera_info          (K)
  /joint_states + /odom                   (drive MMK2FK -> camera-in-world)
        |
        v  YOLO detector -> bbox centre (u,v)
        v  pixel2cam: deproject (u,v,depth) with K  -> camera-frame point
        v  T_cam_world @ p_cam (MMK2FK headeye site) -> WORLD point
        |
        v  publish /kele/detections (vision_msgs/Detection3DArray, world frame)
           publish /kele/result_image (debug overlay)

The camera->world transform uses the baseline's robot-only MMK2FK model,
fed with the live base pose (odom) + slide/head joints (joint_states).  The
'headeye' site already carries the OpenGL->OpenCV optical-frame flip, so the
deprojected point maps to world with NO extra axis swap (validated to
0.0 mm round-trip error).
"""

import argparse
import json
import math
import sys
from collections import deque
from pathlib import Path

import numpy as np
import cv2
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo, JointState
from nav_msgs.msg import Odometry
from vision_msgs.msg import Detection3DArray, Detection3D, ObjectHypothesisWithPose
from std_msgs.msg import String

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

from kinematics.mmk2_fk import MMK2FK
from perception.aruco_backend import MarkerTracker, OpenCVArucoDetector, TimedFrameTransform
from perception.yolo_backend import YoloBackend
from perception.timing import nearest_timed_sample, public_state_is_fresh
from semantic_map import aruco_id_to_slot

DEFAULT_WEIGHTS = BASELINE_ROOT / "weights" / "kele.pt"


class KeleDetectNode(Node):
    def __init__(self, weights=DEFAULT_WEIGHTS, pub_res_img=True, device="auto", confidence=0.65, minimum_inference_interval_sec=0.10, maximum_state_age_sec=0.20, publish_aruco=False):
        super().__init__("kele_detect")
        self.bridge = CvBridge()
        self.pub_res_img = pub_res_img

        # camera intrinsics (from camera_info)
        self.K = None
        self._depth_msg = None
        self.depth_stamp = None
        self._depth_history = deque(maxlen=60)

        # live robot state for the camera->world transform
        self.fk = MMK2FK()
        self.base_pos = None        # [x, y, z]
        self.base_quat = None       # [w, x, y, z]
        self.slide = 0.0
        self.head = [0.0, 0.0]
        self.joint_stamp = None
        self.odom_stamp = None
        self._joint_history = deque(maxlen=120)
        self._odom_history = deque(maxlen=120)
        self.last_inference_stamp = None
        self.minimum_inference_interval_sec = float(minimum_inference_interval_sec)
        self.maximum_state_age_sec = float(maximum_state_age_sec)
        self.publish_aruco = bool(publish_aruco)
        if self.minimum_inference_interval_sec < 0.0 or self.maximum_state_age_sec <= 0.0:
            raise ValueError("perception timing thresholds are invalid")

        self.detector = YoloBackend(weights, confidence=confidence, device=device)
        self.aruco_detector = OpenCVArucoDetector() if self.publish_aruco else None
        self.aruco_tracker = (
            MarkerTracker(minimum_observations=3, window_size=5, maximum_age_sec=1.2)
            if self.publish_aruco else None
        )
        self.get_logger().info(f"kele_detect up; weights={weights}")

        # subscriptions
        self.create_subscription(CameraInfo, "/head_camera/color/camera_info",
                                 self.camera_info_cb, 10)
        self.create_subscription(Image, "/head_camera/aligned_depth_to_color/image_raw",
                                 self.depth_cb, 10)
        self.create_subscription(Image, "/head_camera/color/image_raw",
                                 self.rgb_cb, 10)
        self.create_subscription(JointState, "/joint_states", self.js_cb, 10)
        self.create_subscription(Odometry, "/slamware_ros_sdk_server_node/odom",
                                 self.odom_cb, 10)

        # publishers
        self.det_pub = self.create_publisher(Detection3DArray, "/kele/detections", 10)
        self.img_pub = self.create_publisher(Image, "/kele/result_image", 5)
        self.aruco_pub = (
            self.create_publisher(String, "/baseline/aruco_observations", 10)
            if self.publish_aruco else None
        )
        self.quality_pub = self.create_publisher(String, "/kele/observation_quality", 10)

    # ---- state callbacks ----
    def camera_info_cb(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)
        if self.aruco_detector is not None:
            self.aruco_detector.set_camera_info(
                self.K,
                np.asarray(msg.d, dtype=float),
                frame_id=msg.header.frame_id or "head_camera",
            )

    def depth_cb(self, msg: Image):
        self._depth_msg = msg
        self.depth_stamp = self.stamp_sec(msg.header.stamp)
        self._depth_history.append((self.depth_stamp, msg))

    def js_cb(self, msg: JointState):
        jp = {n: msg.position[i] for i, n in enumerate(msg.name) if i < len(msg.position)}
        self.slide = jp.get("slide_joint", self.slide)
        self.head = [jp.get("head_yaw_joint", self.head[0]),
                     jp.get("head_pitch_joint", self.head[1])]
        self.joint_stamp = self.stamp_sec(msg.header.stamp)
        self._joint_history.append((self.joint_stamp, {
            "slide_joint": float(self.slide),
            "head_yaw_joint": float(self.head[0]),
            "head_pitch_joint": float(self.head[1]),
        }))

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.base_pos = [p.x, p.y, p.z]
        self.base_quat = [q.w, q.x, q.y, q.z]
        self.odom_stamp = self.stamp_sec(msg.header.stamp)
        self._odom_history.append((self.odom_stamp, {
            "base_pos": tuple(map(float, self.base_pos)),
            "base_quat": tuple(map(float, self.base_quat)),
        }))

    @staticmethod
    def stamp_sec(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def state_is_fresh(self, timestamp):
        stamps = (self.depth_stamp, self.joint_stamp, self.odom_stamp)
        return public_state_is_fresh(timestamp, stamps, self.maximum_state_age_sec)

    def time_aligned_public_state(self, timestamp):
        """Select public robot/depth samples nearest to one RGB capture."""
        depth = nearest_timed_sample(timestamp, self._depth_history)
        joints = nearest_timed_sample(timestamp, self._joint_history)
        odom = nearest_timed_sample(timestamp, self._odom_history)
        if depth is None or joints is None or odom is None:
            return None
        stamps = (depth[0], joints[0], odom[0])
        maximum_error = max(abs(timestamp - stamp) for stamp in stamps)
        if maximum_error > self.maximum_state_age_sec:
            return None
        return {
            "depth_stamp": float(depth[0]),
            "depth_msg": depth[1],
            "joint_stamp": float(joints[0]),
            "joint_positions": dict(joints[1]),
            "odom_stamp": float(odom[0]),
            "base_pos": tuple(odom[1]["base_pos"]),
            "base_quat": tuple(odom[1]["base_quat"]),
            "maximum_sync_error_sec": float(maximum_error),
        }

    # ---- camera->world transform from live state ----
    def camera_world_tmat(self, *, base_pos=None, base_quat=None, slide=None, head=None):
        """4x4 camera(optical)->world built from odom + slide/head via MMK2FK."""
        selected_base_pos = self.base_pos if base_pos is None else base_pos
        selected_base_quat = self.base_quat if base_quat is None else base_quat
        selected_slide = self.slide if slide is None else slide
        selected_head = self.head if head is None else head
        if selected_base_pos is None or selected_base_quat is None:
            return None
        self.fk.set_base_pose(selected_base_pos, selected_base_quat)
        self.fk.set_slide_joint(float(selected_slide))
        self.fk.set_head_joints([float(selected_head[0]), float(selected_head[1])])
        pos, quat = self.fk.get_head_camera_pose()   # quat wxyz, world
        T = np.eye(4)
        T[:3, 3] = pos
        T[:3, :3] = Rotation.from_quat(quat[[1, 2, 3, 0]]).as_matrix()
        return T

    def pixel_to_cam(self, u, v, depth_m):
        """Deproject a pixel + metric depth to a camera-optical-frame point."""
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]
        x = (u - cx) * depth_m / fx
        y = (v - cy) * depth_m / fy
        return np.array([x, y, depth_m])

    @staticmethod
    def patch_depth_m(depth_img, u, v, r=4):
        """Median depth (m) over a patch, ignoring zero (invalid) pixels."""
        h, w = depth_img.shape[:2]
        y0, y1 = max(0, v - r), min(h, v + r + 1)
        x0, x1 = max(0, u - r), min(w, u + r + 1)
        patch = depth_img[y0:y1, x0:x1].astype(np.float32)
        valid = patch[patch > 0]
        return float(np.median(valid)) * 1e-3 if len(valid) else 0.0

    @staticmethod
    def bbox_depth_m(depth_img, u, v, width, height, inset_fraction=0.15):
        """Robust median depth from the inner object bbox."""
        image_height, image_width = depth_img.shape[:2]
        half_width = max(1.0, float(width) * 0.5)
        half_height = max(1.0, float(height) * 0.5)
        inset_x = half_width * float(inset_fraction)
        inset_y = half_height * float(inset_fraction)
        x0 = max(0, int(np.floor(float(u) - half_width + inset_x)))
        x1 = min(image_width, int(np.ceil(float(u) + half_width - inset_x)))
        y0 = max(0, int(np.floor(float(v) - half_height + inset_y)))
        y1 = min(image_height, int(np.ceil(float(v) + half_height - inset_y)))
        if x1 <= x0 or y1 <= y0:
            return 0.0
        region = depth_img[y0:y1, x0:x1].astype(np.float32)
        valid = region[np.isfinite(region) & (region > 0)]
        return float(np.median(valid)) * 1e-3 if len(valid) else 0.0

    @staticmethod
    def bbox_depth_statistics(depth_img, u, v, width, height, inset_fraction=0.15):
        """Return robust depth statistics and an explicit ROI truncation metric."""
        image_height, image_width = depth_img.shape[:2]
        half_width = max(1.0, float(width) * 0.5)
        half_height = max(1.0, float(height) * 0.5)
        inset_x = half_width * float(inset_fraction)
        inset_y = half_height * float(inset_fraction)
        raw_x0 = float(u) - half_width + inset_x
        raw_x1 = float(u) + half_width - inset_x
        raw_y0 = float(v) - half_height + inset_y
        raw_y1 = float(v) + half_height - inset_y
        x0, x1 = max(0, int(np.floor(raw_x0))), min(image_width, int(np.ceil(raw_x1)))
        y0, y1 = max(0, int(np.floor(raw_y0))), min(image_height, int(np.ceil(raw_y1)))
        if x1 <= x0 or y1 <= y0:
            return {
                "valid_count": 0, "valid_ratio": 0.0, "median_m": 0.0,
                "mad_m": math.inf, "percentiles_m": [math.nan] * 3,
                "bbox_truncation": 1.0,
            }
        region = np.asarray(depth_img[y0:y1, x0:x1], dtype=np.float64)
        valid = region[np.isfinite(region) & (region > 0.0)] * 1e-3
        median = float(np.median(valid)) if valid.size else 0.0
        mad = float(np.median(np.abs(valid - median))) if valid.size else math.inf
        percentiles = np.percentile(valid, [10, 50, 90]).tolist() if valid.size else [math.nan] * 3
        depth_spread = float(percentiles[2] - percentiles[0]) if valid.size else math.inf
        outside = max(0.0, -raw_x0) + max(0.0, raw_x1 - image_width)
        outside += max(0.0, -raw_y0) + max(0.0, raw_y1 - image_height)
        perimeter = max(raw_x1 - raw_x0, 1.0) * 2.0 + max(raw_y1 - raw_y0, 1.0) * 2.0
        return {
            "valid_count": int(valid.size),
            "valid_ratio": float(valid.size / max(region.size, 1)),
            "median_m": median,
            "mad_m": mad,
            "percentiles_m": [float(value) for value in percentiles],
            "bbox_truncation": float(np.clip(outside / max(perimeter, 1.0), 0.0, 1.0)),
            "occlusion_indicator": bool(
                valid.size == 0 or valid.size / max(region.size, 1) < 0.25
                or mad > 0.03 or depth_spread > 0.12
            ),
        }

    # ---- main RGB callback ----
    def rgb_cb(self, msg: Image):
        if self.K is None or self._depth_msg is None:
            return
        timestamp = self.stamp_sec(msg.header.stamp)
        aligned_state = self.time_aligned_public_state(timestamp)
        if aligned_state is None:
            return
        if self.last_inference_stamp is not None and timestamp - self.last_inference_stamp < self.minimum_inference_interval_sec:
            return
        self.last_inference_stamp = timestamp
        T_cam_world = self.camera_world_tmat(
            base_pos=aligned_state["base_pos"],
            base_quat=aligned_state["base_quat"],
            slide=aligned_state["joint_positions"]["slide_joint"],
            head=(
                aligned_state["joint_positions"]["head_yaw_joint"],
                aligned_state["joint_positions"]["head_pitch_joint"],
            ),
        )
        if T_cam_world is None:
            return

        rgb = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        depth = self.bridge.imgmsg_to_cv2(aligned_state["depth_msg"])  # mono16, mm

        self.publish_integrated_aruco(rgb, msg, timestamp, T_cam_world)

        dets = self.detector.detect(rgb)

        out = []
        vis = rgb.copy() if self.pub_res_img else rgb
        for d in dets:
            u, v = int(d["x"]), int(d["y"])
            depth_stats = self.bbox_depth_statistics(depth, u, v, d["w"], d["h"])
            depth_m = depth_stats["median_m"]
            if depth_m <= 0.0:
                continue
            p_cam = self.pixel_to_cam(u, v, depth_m)
            p_world = (T_cam_world @ np.array([p_cam[0], p_cam[1], p_cam[2], 1.0]))[:3]

            rec = {
                "class": d["class"],
                "conf": d.get("conf", 0.0),
                "world": p_world,
                "camera": p_cam,
                "bbox": (u, v, int(d["w"]), int(d["h"])),
                "depth": depth_stats,
            }
            out.append(rec)

            if self.pub_res_img:
                w, h = int(d["w"]), int(d["h"])
                cv2.rectangle(vis, (u - w // 2, v - h // 2),
                              (u + w // 2, v + h // 2), (0, 255, 0), 2)
                cv2.putText(vis, f"{d['class']} ({p_world[0]:.2f},{p_world[1]:.2f},{p_world[2]:.2f})",
                            (u - 60, v - h // 2 - 6), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 255, 0), 1)

        self.publish_detections(out, msg.header.stamp)
        for rec in out:
            self.quality_pub.publish(String(data=json.dumps({
                "timestamp": timestamp,
                "image_timestamp": timestamp,
                "depth_timestamp": aligned_state["depth_stamp"],
                "joint_timestamp": aligned_state["joint_stamp"],
                "odom_timestamp": aligned_state["odom_stamp"],
                "maximum_sync_error_sec": aligned_state["maximum_sync_error_sec"],
                "class": rec["class"],
                "confidence": rec["conf"],
                "bbox": list(rec["bbox"]),
                "object_camera_pose": rec["camera"].tolist(),
                "object_world_pose": rec["world"].tolist(),
                "depth": rec["depth"],
                "bbox_truncation": rec["depth"]["bbox_truncation"],
                "occlusion_indicator": rec["depth"]["occlusion_indicator"],
            }, sort_keys=True)))
        if self.pub_res_img:
            result = self.bridge.cv2_to_imgmsg(vis, "bgr8")
            result.header = msg.header
            self.img_pub.publish(result)

    def publish_integrated_aruco(self, rgb, msg, timestamp, camera_to_world):
        if self.aruco_detector is None or self.aruco_tracker is None:
            return
        frame_id = msg.header.frame_id or "head_camera"
        self.aruco_detector.set_frame_transform(TimedFrameTransform(
            camera_to_world, frame_id, "world", timestamp
        ))
        observations = self.aruco_detector.detect(
            rgb, timestamp=timestamp, frame_id=frame_id
        )
        current_ids = {observation.marker_id for observation in observations}
        for track in self.aruco_tracker.update(observations, now=timestamp):
            if not track.stable or track.pose is None or track.marker_id not in current_ids:
                continue
            slot = aruco_id_to_slot(track.marker_id)
            pixel = self.aruco_detector.last_pixel_evidence.get(track.marker_id)
            payload = {
                "marker_id": track.marker_id,
                "shelf": slot.shelf,
                "layer": slot.layer,
                "column": slot.column,
                "timestamp": track.last_seen,
                "world_pose": [track.pose.x, track.pose.y, track.pose.z],
                "marker_world_timestamp": track.pose.timestamp,
                "samples": track.observation_count,
                "stable": track.stable,
                "confidence": track.confidence,
                "pose_variance": list(track.pose_variance),
                "pose_source": "PUBLIC_SHARED_RGB_CAMERAINFO_ODOM_JOINT_FK",
                "image_corners": None if pixel is None else pixel["corners"],
                "camera_pose": None if self.aruco_detector.last_camera_poses.get(track.marker_id) is None else list(self.aruco_detector.last_camera_poses[track.marker_id]),
                "camera_timestamp": timestamp,
            }
            self.aruco_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def publish_detections(self, recs, stamp):
        msg = Detection3DArray()
        msg.header.stamp = stamp
        msg.header.frame_id = "world"
        for r in recs:
            det = Detection3D()
            det.header = msg.header
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = str(r["class"])
            hyp.hypothesis.score = float(r["conf"])
            hyp.pose.pose.position.x = float(r["world"][0])
            hyp.pose.pose.position.y = float(r["world"][1])
            hyp.pose.pose.position.z = float(r["world"][2])
            det.results.append(hyp)
            center_u, center_v, width, height = r["bbox"]
            det.bbox.center.position.x = float(center_u)
            det.bbox.center.position.y = float(center_v)
            det.bbox.size.x = float(width)
            det.bbox.size.y = float(height)
            msg.detections.append(det)
        self.det_pub.publish(msg)


def main():
    parser = argparse.ArgumentParser(description="kele perception node")
    parser.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS,
                        help="YOLO checkpoint path")
    parser.add_argument("--confidence", type=float, default=0.65,
                        help="minimum detection confidence")
    parser.add_argument("--no-result-image", action="store_true",
                        help="disable /kele/result_image publishing")
    parser.add_argument("--device", default="auto", choices=["auto", "cpu", "cuda"],
                        help="YOLO inference device (default: auto)")
    parser.add_argument("--minimum-inference-interval", type=float, default=0.10,
                        help="minimum seconds between public RGB inference frames")
    parser.add_argument("--publish-aruco", action="store_true",
                        help="publish stable ArUco observations from the same RGB frames")
    args = parser.parse_args()

    rclpy.init()
    node = KeleDetectNode(weights=args.weights,
                          pub_res_img=not args.no_result_image,
                          device=args.device,
                          confidence=args.confidence,
                          minimum_inference_interval_sec=args.minimum_inference_interval,
                          publish_aruco=args.publish_aruco)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
