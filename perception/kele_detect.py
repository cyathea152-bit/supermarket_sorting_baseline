#!/usr/bin/env python3
"""Nine-class detector and task-filtered RGB-D localizer.

Pipeline
--------
  /head_camera/color/image_raw            (RGB,  bgr8 / rgb8)
  /head_camera/aligned_depth_to_color/... (depth, mono16 in mm)
  /head_camera/color/camera_info          (K)
  /joint_states                           (client FK -> camera-in-base)
        |
        v  YOLO detector -> bbox centre (u,v)
        v  pixel2cam: deproject (u,v,depth) with K  -> camera-frame point
        v  T_base_camera @ p_cam -> base_link point
        |
        v  publish /kele/raw_detections (all classes, 2D)
           publish /kele/detections (all valid task candidates, base_link)
           publish /kele/localization_diagnostics (valid and rejected JSON)
           publish /kele/result_image (debug overlay)

The public ``headeye`` site represents optical coordinates (+x right, +y down,
+z forward), so no manual axis swap is applied.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo, JointState
from std_msgs.msg import String
from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    Detection3DArray,
    Detection3D,
    ObjectHypothesisWithPose,
)
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

BASELINE_ROOT = Path(__file__).resolve().parents[1]
if str(BASELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(BASELINE_ROOT))

from perception.camera_transform_node import joint_position_map
from perception.camera_transform_provider import CameraTransformError, compute_from_joint_positions
from perception.rgbd_localization import (
    CameraIntrinsics,
    DepthConfig,
    RejectReason,
    localize_task_candidates,
)
from perception.target_selector import current_task_target
from perception.yolo_backend import YoloBackend

DEFAULT_WEIGHTS = BASELINE_ROOT / "weights" / "supermarket_9class_final.pt"


class KeleDetectNode(Node):
    def __init__(
        self,
        weights=DEFAULT_WEIGHTS,
        pub_res_img=True,
        device="auto",
        confidence=0.65,
        roi_fraction=0.4,
        min_depth_m=0.1,
        max_depth_m=7.0,
        min_depth_pixels=9,
        min_depth_ratio=0.1,
        mad_scale=3.5,
        max_sensor_skew=0.2,
    ):
        super().__init__("kele_detect")
        self.bridge = CvBridge()
        self.pub_res_img = pub_res_img

        self.intrinsics = None
        self.camera_frame = None
        self._depth_msg = None
        self.transform_base_camera = None
        self.transform_stamp = None
        self.transform_reject_reason = RejectReason.TF_UNAVAILABLE
        self.current_task = None
        self.max_sensor_skew = float(max_sensor_skew)
        self.depth_config = DepthConfig(
            roi_fraction=roi_fraction,
            min_depth_m=min_depth_m,
            max_depth_m=max_depth_m,
            min_valid_pixels=min_depth_pixels,
            min_valid_ratio=min_depth_ratio,
            mad_scale=mad_scale,
        )

        self.detector = YoloBackend(weights, confidence=confidence, device=device)
        self.get_logger().info(f"kele_detect up; weights={weights}")

        # subscriptions
        self.create_subscription(CameraInfo, "/head_camera/color/camera_info",
                                 self.camera_info_cb, 10)
        self.create_subscription(Image, "/head_camera/aligned_depth_to_color/image_raw",
                                 self.depth_cb, 10)
        self.create_subscription(Image, "/head_camera/color/image_raw",
                                 self.rgb_cb, 10)
        self.create_subscription(JointState, "/joint_states", self.js_cb, 10)
        task_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, "/supermarket_sorting/task", self.task_cb, task_qos)

        # publishers
        self.det_pub = self.create_publisher(Detection3DArray, "/kele/detections", 10)
        self.raw_det_pub = self.create_publisher(Detection2DArray, "/kele/raw_detections", 10)
        self.diag_pub = self.create_publisher(String, "/kele/localization_diagnostics", 10)
        self.img_pub = self.create_publisher(Image, "/kele/result_image", 5)

    # ---- state callbacks ----
    def camera_info_cb(self, msg: CameraInfo):
        try:
            self.intrinsics = CameraIntrinsics.from_camera_matrix(msg.k)
            if msg.header.frame_id:
                self.camera_frame = msg.header.frame_id
        except ValueError as exc:
            self.intrinsics = None
            self.get_logger().warning(f"invalid CameraInfo: {exc}")

    def depth_cb(self, msg: Image):
        self._depth_msg = msg
        if msg.header.frame_id:
            self.camera_frame = msg.header.frame_id

    def js_cb(self, msg: JointState):
        try:
            self.transform_base_camera = compute_from_joint_positions(
                joint_position_map(msg)
            )
            self.transform_stamp = msg.header.stamp
            self.transform_reject_reason = None
        except (CameraTransformError, ValueError) as exc:
            self.transform_base_camera = None
            self.transform_stamp = None
            self.transform_reject_reason = RejectReason.FK_INVALID
            self.get_logger().warning(f"invalid joint state for camera FK: {exc}")

    def task_cb(self, msg: String):
        try:
            self.current_task = current_task_target(msg.data)
        except ValueError as exc:
            self.current_task = None
            self.get_logger().warning(f"invalid task message: {exc}")

    @staticmethod
    def stamp_seconds(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def transform_unavailable_reason(self, rgb_stamp):
        if self.transform_base_camera is None or self.transform_stamp is None:
            return self.transform_reject_reason or RejectReason.TF_UNAVAILABLE
        skew = abs(self.stamp_seconds(rgb_stamp) - self.stamp_seconds(self.transform_stamp))
        return RejectReason.JOINT_TIMESTAMP_MISMATCH if skew > self.max_sensor_skew else None

    # ---- main RGB callback ----
    def rgb_cb(self, msg: Image):
        if msg.header.frame_id:
            self.camera_frame = msg.header.frame_id
        rgb = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        dets = self.detector.detect(rgb)
        self.publish_raw_detections(dets, msg.header)

        unavailable_reason = self.transform_unavailable_reason(msg.header.stamp)
        if self._depth_msg is None:
            depth = np.empty((0, 0), dtype=np.float32)
            depth_encoding = ""
            unavailable_reason = unavailable_reason or RejectReason.NO_VALID_DEPTH
        else:
            depth = self.bridge.imgmsg_to_cv2(self._depth_msg)
            depth_encoding = self._depth_msg.encoding
            depth_skew = abs(
                self.stamp_seconds(msg.header.stamp)
                - self.stamp_seconds(self._depth_msg.header.stamp)
            )
            if depth_skew > self.max_sensor_skew:
                unavailable_reason = RejectReason.RGB_DEPTH_TIMESTAMP_MISMATCH

        task_kind = self.current_task.kind if self.current_task else None
        result = localize_task_candidates(
            dets,
            task_kind,
            depth,
            depth_encoding,
            self.intrinsics,
            self.transform_base_camera,
            self.depth_config,
            unavailable_reason,
        )
        vis = rgb.copy() if self.pub_res_img else rgb
        for candidate in result.candidates:
            if self.pub_res_img:
                x1, y1, x2, y2 = map(int, candidate.bbox_xyxy)
                color = (0, 255, 0) if candidate.valid else (0, 0, 255)
                cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
                if candidate.valid:
                    base = candidate.base_xyz
                    text = (
                        f"{candidate.class_name} {candidate.confidence:.2f} "
                        f"D={candidate.depth_m:.2f} base=({base[0]:.2f},"
                        f"{base[1]:.2f},{base[2]:.2f}) VALID"
                    )
                else:
                    text = f"{candidate.class_name} INVALID {candidate.reject_reason.value}"
                cv2.putText(vis, text, (x1, max(15, y1 - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
        if self.pub_res_img and not result.candidates:
            cv2.putText(vis, "TASK TARGET: NONE", (20, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        self.publish_detections(result.candidates, msg.header.stamp)
        self.publish_diagnostics(result, dets, msg.header.stamp)
        if self.pub_res_img:
            image_message = self.bridge.cv2_to_imgmsg(vis, "bgr8")
            image_message.header = msg.header
            self.img_pub.publish(image_message)

    def publish_detections(self, candidates, stamp):
        msg = Detection3DArray()
        msg.header.stamp = stamp
        msg.header.frame_id = "base_link"
        for candidate in candidates:
            if not candidate.valid:
                continue
            det = Detection3D()
            det.header = msg.header
            hyp = ObjectHypothesisWithPose()
            # vision_msgs exposes one string class_id field. Keep publishing
            # the model's human-readable name here for established consumers;
            # the numeric class id remains available in the internal record.
            hyp.hypothesis.class_id = candidate.class_name
            hyp.hypothesis.score = candidate.confidence
            hyp.pose.pose.position.x = candidate.base_xyz[0]
            hyp.pose.pose.position.y = candidate.base_xyz[1]
            hyp.pose.pose.position.z = candidate.base_xyz[2]
            det.results.append(hyp)
            # Preserve the detector's image-space box for visual-only checks.
            # Detection3D has no native pixel-box field, so the established
            # baseline convention stores (center_u, center_v, width, height)
            # in bbox x/y and size x/y; z remains zero.
            det.bbox.center.position.x = candidate.center_u
            det.bbox.center.position.y = candidate.center_v
            det.bbox.size.x = candidate.bbox_xyxy[2] - candidate.bbox_xyxy[0]
            det.bbox.size.y = candidate.bbox_xyxy[3] - candidate.bbox_xyxy[1]
            msg.detections.append(det)
        self.det_pub.publish(msg)

    def publish_raw_detections(self, detections, header):
        message = Detection2DArray()
        message.header = header
        for record in detections:
            detection = Detection2D()
            detection.header = header
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = record["class_name"]
            hypothesis.hypothesis.score = float(record["conf"])
            detection.results.append(hypothesis)
            detection.bbox.center.position.x = float(record["x"])
            detection.bbox.center.position.y = float(record["y"])
            detection.bbox.size_x = float(record["w"])
            detection.bbox.size_y = float(record["h"])
            message.detections.append(detection)
        self.raw_det_pub.publish(message)

    def publish_diagnostics(self, result, raw_detections, stamp):
        def stamp_dict(value):
            if value is None:
                return None
            return {"sec": int(value.sec), "nanosec": int(value.nanosec)}

        rgb_stamp = stamp_dict(stamp)
        depth_stamp = stamp_dict(
            self._depth_msg.header.stamp if self._depth_msg is not None else None
        )
        joint_stamp = stamp_dict(self.transform_stamp)
        rows = []
        for candidate in result.candidates:
            x1, y1, x2, y2 = candidate.bbox_xyxy
            camera = candidate.camera_xyz or (None, None, None)
            base = candidate.base_xyz or (None, None, None)
            rows.append({
                "class_id": candidate.class_id,
                "class_name": candidate.class_name,
                "confidence": candidate.confidence,
                "bbox_x1": x1, "bbox_y1": y1, "bbox_x2": x2, "bbox_y2": y2,
                "center_u": candidate.center_u, "center_v": candidate.center_v,
                "depth_m": candidate.depth_m,
                "valid_depth_pixel_count": candidate.valid_depth_pixel_count,
                "depth_valid_ratio": candidate.depth_valid_ratio,
                "camera_x": camera[0], "camera_y": camera[1], "camera_z": camera[2],
                "base_x": base[0], "base_y": base[1], "base_z": base[2],
                "valid": candidate.valid,
                "reject_reason": candidate.reject_reason.value,
                "rgb_stamp": rgb_stamp,
                "depth_stamp": depth_stamp,
                "joint_stamp": joint_stamp,
            })
        payload = {
            "stamp": rgb_stamp,
            "rgb_stamp": rgb_stamp,
            "depth_stamp": depth_stamp,
            "joint_stamp": joint_stamp,
            "camera_frame": self.camera_frame,
            "base_frame": "base_link",
            "task_kind": result.task_kind,
            "raw_classes": [item["class_name"] for item in raw_detections],
            "raw_detection_count": result.raw_detection_count,
            "task_detection_count": result.task_detection_count,
            "candidate_count": len(result.candidates),
            "target_valid": result.target_valid,
            "reject_reason": result.reject_reason.value,
            "candidates": rows,
        }
        message = String()
        message.data = json.dumps(payload, separators=(",", ":"), allow_nan=False)
        self.diag_pub.publish(message)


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
    parser.add_argument("--roi-fraction", type=float, default=0.4)
    parser.add_argument("--min-depth-m", type=float, default=0.1)
    parser.add_argument("--max-depth-m", type=float, default=7.0)
    parser.add_argument("--min-depth-pixels", type=int, default=9)
    parser.add_argument("--min-depth-ratio", type=float, default=0.1)
    parser.add_argument("--mad-scale", type=float, default=3.5)
    parser.add_argument("--max-sensor-skew", type=float, default=0.2)
    args = parser.parse_args()

    rclpy.init()
    node = KeleDetectNode(weights=args.weights,
                          pub_res_img=not args.no_result_image,
                          device=args.device,
                          confidence=args.confidence,
                          roi_fraction=args.roi_fraction,
                          min_depth_m=args.min_depth_m,
                          max_depth_m=args.max_depth_m,
                          min_depth_pixels=args.min_depth_pixels,
                          min_depth_ratio=args.min_depth_ratio,
                          mad_scale=args.mad_scale,
                          max_sensor_skew=args.max_sensor_skew)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
