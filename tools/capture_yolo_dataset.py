#!/usr/bin/env python3
"""Capture interval-spaced JPEGs from a ROS 2 image topic for YOLO labeling."""

import argparse
import re
import time
from pathlib import Path


def parse_args():
    parser = argparse.ArgumentParser(
        description="Capture JPEG images from a ROS 2 sensor_msgs/Image topic."
    )
    parser.add_argument(
        "--output",
        type=Path,
        required=True,
        help="output directory, for example datasets/raw/kele",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=0.5,
        help="minimum wall-clock seconds between saved images (default: 0.5)",
    )
    parser.add_argument(
        "--topic",
        default="/head_camera/color/image_raw",
        help="ROS image topic (default: /head_camera/color/image_raw)",
    )
    parser.add_argument(
        "--scene",
        help=(
            "optional scene subdirectory, such as seed_001; keeping each seed in "
            "a separate directory prevents train/validation leakage"
        ),
    )
    parser.add_argument(
        "--quality",
        type=int,
        default=95,
        help="JPEG quality from 1 to 100 (default: 95)",
    )
    parser.add_argument(
        "--max-images",
        type=int,
        help="save this many images and exit normally (default: no limit)",
    )
    return parser.parse_args()


def validate_scene_name(value: str) -> str:
    if value in {"", ".", ".."} or not re.fullmatch(r"[A-Za-z0-9_.-]+", value):
        raise ValueError(
            "--scene must contain only letters, digits, dot, underscore, or hyphen"
        )
    return value


def next_image_index(output_dir: Path) -> int:
    indices = [int(path.stem) for path in output_dir.glob("[0-9]*.jpg") if path.stem.isdigit()]
    return max(indices, default=0) + 1


def main():
    args = parse_args()
    if args.interval <= 0:
        raise SystemExit("--interval must be greater than zero")
    if not 1 <= args.quality <= 100:
        raise SystemExit("--quality must be between 1 and 100")
    if args.max_images is not None and args.max_images <= 0:
        raise SystemExit("--max-images must be greater than zero")

    output_dir = args.output.expanduser()
    if args.scene:
        try:
            output_dir /= validate_scene_name(args.scene)
        except ValueError as exc:
            raise SystemExit(str(exc)) from exc
    output_dir.mkdir(parents=True, exist_ok=True)

    # Import ROS dependencies only after parsing so --help also works outside ROS.
    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    class DatasetCaptureNode(Node):
        def __init__(self):
            super().__init__("capture_yolo_dataset")
            self.bridge = CvBridge()
            self.output_dir = output_dir
            self.index = next_image_index(output_dir)
            self.last_saved_at = None
            self.saved_count = 0
            self.done = False
            self.create_subscription(
                Image, args.topic, self.image_cb, 10
            )
            self.get_logger().info(
                f"capturing {args.topic} to {output_dir} every {args.interval:.3f}s; "
                f"next image={self.index:06d}.jpg"
            )

        def image_cb(self, msg):
            now = time.monotonic()
            if (
                self.last_saved_at is not None
                and now - self.last_saved_at < args.interval
            ):
                return

            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            destination = self.output_dir / f"{self.index:06d}.jpg"
            temporary = destination.with_name(f".{destination.stem}.writing.jpg")
            written = cv2.imwrite(
                str(temporary), image, [cv2.IMWRITE_JPEG_QUALITY, args.quality]
            )
            if not written:
                self.get_logger().error(f"failed to encode {destination}")
                return
            temporary.replace(destination)

            self.last_saved_at = now
            self.index += 1
            self.saved_count += 1
            self.get_logger().info(f"saved {destination}")
            if args.max_images is not None and self.saved_count >= args.max_images:
                self.get_logger().info(f"reached --max-images={args.max_images}; stopping")
                self.done = True

    rclpy.init()
    node = DatasetCaptureNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(f"capture stopped; saved {node.saved_count} images")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
