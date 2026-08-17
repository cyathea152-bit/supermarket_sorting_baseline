#!/usr/bin/env python3
"""检查 YOLO 采集图片的完整性、亮度和连续帧差异。"""

import argparse
from collections import Counter
from pathlib import Path


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="待检查的图片目录")
    parser.add_argument(
        "--details",
        type=int,
        default=5,
        help="输出前多少张有效图片的详细信息（默认：5）",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if args.details < 0:
        raise SystemExit("--details 不能小于 0")

    input_dir = args.input.expanduser()
    if not input_dir.is_dir():
        raise SystemExit(f"图片目录不存在：{input_dir}")

    # 延迟导入，确保未安装 OpenCV 的环境仍可正常查看 --help。
    import cv2
    import numpy as np

    image_paths = sorted(
        path
        for path in input_dir.rglob("*")
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    )
    if not image_paths:
        raise SystemExit(f"目录中没有 JPEG/PNG 图片：{input_dir}")

    valid = []
    invalid = []
    black = []
    white = []
    shape_counts = Counter()

    for path in image_paths:
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None or image.size == 0:
            invalid.append((path, "无法解码或尺寸为 0"))
            continue
        if image.ndim != 3 or image.shape[2] != 3:
            invalid.append((path, f"通道异常：shape={image.shape}"))
            continue

        minimum = int(image.min())
        maximum = int(image.max())
        mean = float(image.mean())
        record = {
            "path": path,
            "image": image,
            "shape": tuple(int(value) for value in image.shape),
            "mean": mean,
            "min": minimum,
            "max": maximum,
        }
        valid.append(record)
        shape_counts[record["shape"]] += 1
        if maximum <= 2:
            black.append(path)
        if minimum >= 253:
            white.append(path)

    frame_differences = []
    for previous, current in zip(valid, valid[1:]):
        if previous["shape"] != current["shape"]:
            continue
        difference = float(
            np.mean(
                cv2.absdiff(previous["image"], current["image"]),
                dtype=np.float64,
            )
        )
        frame_differences.append(difference)

    print(f"image count: {len(image_paths)}")
    print(f"valid image count: {len(valid)}")
    print(f"invalid image count: {len(invalid)}")
    print(f"shape: {dict(shape_counts)}")
    if valid:
        means = [record["mean"] for record in valid]
        print(
            "mean brightness: "
            f"mean={np.mean(means):.3f}, min={min(means):.3f}, max={max(means):.3f}"
        )
        print(f"pixel range: min={min(record['min'] for record in valid)}, "
              f"max={max(record['max'] for record in valid)}")
    print(f"black image count: {len(black)}")
    print(f"white image count: {len(white)}")
    if frame_differences:
        print(
            "consecutive-frame difference: "
            f"mean={np.mean(frame_differences):.3f}, "
            f"min={min(frame_differences):.3f}, "
            f"max={max(frame_differences):.3f}, "
            f"pairs={len(frame_differences)}"
        )
    else:
        print("consecutive-frame difference: N/A")

    for record in valid[: args.details]:
        print(
            f"detail: {record['path']} shape={record['shape']} "
            f"mean={record['mean']:.3f} min={record['min']} max={record['max']}"
        )
    for path, reason in invalid:
        print(f"invalid: {path}: {reason}")

    if invalid or black or white:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
