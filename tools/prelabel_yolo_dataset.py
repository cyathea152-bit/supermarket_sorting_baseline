#!/usr/bin/env python3
"""Generate machine-created YOLO candidate labels for human review.

This tool deliberately writes to a separate preannotation tree. Its output is
not ground truth and must not be used for training before manual review.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Iterator


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
REVIEW_ZERO = "A_ZERO_DETECTIONS"
REVIEW_LOW = "B_LOW_CONFIDENCE"
REVIEW_NORMAL = "C_NORMAL"
REVIEW_MULTIPLE = "D_MULTIPLE_DETECTIONS"
REVIEW_ORDER = {
    REVIEW_ZERO: 1,
    REVIEW_LOW: 2,
    REVIEW_MULTIPLE: 3,
    REVIEW_NORMAL: 4,
}


@dataclass(frozen=True)
class Detection:
    class_id: int
    class_name: str
    confidence: float
    cx: float
    cy: float
    width: float
    height: float
    xyxy_pixels: tuple[int, int, int, int]

    def yolo_line(self) -> str:
        return (
            f"{self.class_id} {self.cx:.8f} {self.cy:.8f} "
            f"{self.width:.8f} {self.height:.8f}"
        )

    def audit_record(self) -> dict[str, Any]:
        return {
            "class_id": self.class_id,
            "class_name": self.class_name,
            "confidence": round(self.confidence, 8),
            "bbox": {
                "format": "yolo_xywh_normalized",
                "cx": round(self.cx, 8),
                "cy": round(self.cy, 8),
                "width": round(self.width, 8),
                "height": round(self.height, 8),
            },
            "xyxy_pixels": list(self.xyxy_pixels),
        }


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Use an existing YOLO model to create machine-generated candidate "
            "labels for later human review."
        )
    )
    parser.add_argument("--images", required=True, type=Path, help="input image root")
    parser.add_argument(
        "--output",
        required=True,
        type=Path,
        help="preannotation root; must not be an annotated ground-truth directory",
    )
    parser.add_argument("--weights", required=True, type=Path, help="YOLO .pt weights")
    parser.add_argument("--class-name", required=True, help="expected target class name")
    parser.add_argument(
        "--conf",
        type=float,
        default=0.20,
        help="prediction confidence threshold (default: 0.20)",
    )
    parser.add_argument(
        "--low-conf",
        type=float,
        default=0.40,
        help="detections below this value are prioritised for review (default: 0.40)",
    )
    parser.add_argument(
        "--device",
        default="auto",
        help="inference device accepted by the project backend: auto, cpu, or cuda",
    )
    parser.add_argument(
        "--batch",
        type=int,
        default=1,
        help="Ultralytics inference batch size (default: 1, safest for limited VRAM)",
    )
    parser.add_argument(
        "--diagnostics",
        type=Path,
        default=Path("diagnostics/yolo_prelabel"),
        help="visual review sample directory (default: diagnostics/yolo_prelabel)",
    )
    parser.add_argument(
        "--samples-per-category",
        type=int,
        default=3,
        help="maximum visual samples saved for each review category (default: 3)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="validate inputs and model metadata without writing predictions",
    )
    return parser.parse_args(argv)


def validate_args(args: argparse.Namespace) -> None:
    if not 0.0 <= args.conf <= 1.0:
        raise ValueError("--conf must be between 0 and 1")
    if not args.conf <= args.low_conf <= 1.0:
        raise ValueError("--low-conf must be between --conf and 1")
    if args.batch <= 0:
        raise ValueError("--batch must be positive")
    if args.samples_per_category < 0:
        raise ValueError("--samples-per-category cannot be negative")
    if args.device.lower() not in {"auto", "cpu", "cuda"}:
        raise ValueError("--device must be auto, cpu, or cuda")

    images = args.images.resolve()
    output = args.output.resolve()
    diagnostics = args.diagnostics.resolve()
    if not images.is_dir():
        raise FileNotFoundError(f"image root not found: {args.images}")
    if not args.weights.is_file():
        raise FileNotFoundError(f"weights not found: {args.weights}")
    if images == output or images in output.parents or output in images.parents:
        raise ValueError("--images and --output must not overlap")
    if "annotated" in output.parts:
        raise ValueError("refusing to write machine labels into an annotated directory")
    if output == diagnostics or output in diagnostics.parents or diagnostics in output.parents:
        raise ValueError("--output and --diagnostics must be separate directories")
    ensure_unused_destination(output, "output")
    ensure_unused_destination(diagnostics, "diagnostics")


def ensure_unused_destination(path: Path, label: str) -> None:
    if path.exists() and (not path.is_dir() or any(path.iterdir())):
        raise FileExistsError(f"{label} destination is not empty: {path}")


def discover_images(root: Path) -> list[Path]:
    images = sorted(
        path
        for path in root.rglob("*")
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    )
    if not images:
        raise FileNotFoundError(f"no supported images found below: {root}")

    label_destinations: set[Path] = set()
    for image in images:
        relative = image.relative_to(root)
        label_relative = relative.with_suffix(".txt")
        if label_relative in label_destinations:
            raise ValueError(f"duplicate label destination: {label_relative}")
        label_destinations.add(label_relative)
    return images


def normalise_class_names(names: Any) -> dict[int, str]:
    if isinstance(names, dict):
        return {int(class_id): str(name) for class_id, name in names.items()}
    if isinstance(names, (list, tuple)):
        return {class_id: str(name) for class_id, name in enumerate(names)}
    raise TypeError(f"unsupported model.names type: {type(names).__name__}")


def validate_model_classes(names: Any, target_class: str) -> dict[int, str]:
    class_names = normalise_class_names(names)
    if class_names.get(0) != target_class:
        raise ValueError(
            f"model class 0 is {class_names.get(0)!r}, expected {target_class!r}; "
            "refusing to remap a different class"
        )
    return class_names


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as file_handle:
        for chunk in iter(lambda: file_handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_backend(weights: Path, confidence: float, device: str) -> Any:
    project_root = Path(__file__).resolve().parents[1]
    if str(project_root) not in sys.path:
        sys.path.insert(0, str(project_root))
    from perception.yolo_backend import YoloBackend

    return YoloBackend(weights, confidence=confidence, device=device)


def validate_images(image_paths: Iterable[Path]) -> list[dict[str, str]]:
    import cv2

    invalid: list[dict[str, str]] = []
    for image_path in image_paths:
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if image is None or image.size == 0:
            invalid.append({"image": str(image_path), "reason": "opencv_decode_failed"})
    return invalid


def inference_results(
    model: Any,
    image_paths: list[Path],
    confidence: float,
    device: str,
    batch: int,
) -> Iterator[Any]:
    prediction_device = None if device == "auto" else device
    return iter(
        model.predict(
            source=[str(path) for path in image_paths],
            conf=confidence,
            device=prediction_device,
            batch=batch,
            stream=True,
            verbose=False,
            save=False,
        )
    )


def detections_from_result(result: Any, class_name: str) -> tuple[list[Detection], int]:
    detections: list[Detection] = []
    invalid_boxes = 0
    if result.boxes is None:
        return detections, invalid_boxes

    for box in result.boxes:
        model_class_id = int(box.cls.item())
        if model_class_id != 0:
            continue
        confidence = float(box.conf.item())
        cx, cy, width, height = map(float, box.xywhn[0].detach().cpu().tolist())
        x0, y0, x1, y1 = map(int, box.xyxy[0].detach().cpu().tolist())
        if not valid_yolo_box(cx, cy, width, height):
            invalid_boxes += 1
            continue
        detections.append(
            Detection(
                class_id=0,
                class_name=class_name,
                confidence=confidence,
                cx=cx,
                cy=cy,
                width=width,
                height=height,
                xyxy_pixels=(x0, y0, x1, y1),
            )
        )
    return detections, invalid_boxes


def valid_yolo_box(cx: float, cy: float, width: float, height: float) -> bool:
    return (
        0.0 <= cx <= 1.0
        and 0.0 <= cy <= 1.0
        and 0.0 < width <= 1.0
        and 0.0 < height <= 1.0
    )


def review_category(detections: list[Detection], low_confidence: float) -> str:
    if not detections:
        return REVIEW_ZERO
    if any(detection.confidence < low_confidence for detection in detections):
        return REVIEW_LOW
    if len(detections) > 1:
        return REVIEW_MULTIPLE
    return REVIEW_NORMAL


def seed_name(root: Path, image_path: Path) -> str:
    relative = image_path.relative_to(root)
    return relative.parts[0] if len(relative.parts) > 1 else "root"


def write_label(path: Path, detections: list[Detection]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    content = "".join(f"{detection.yolo_line()}\n" for detection in detections)
    path.write_text(content, encoding="utf-8")


def copy_image(source: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, destination)


def save_visualization(
    image: Any,
    detections: list[Detection],
    destination: Path,
) -> None:
    import cv2

    visual = image.copy()
    for detection in detections:
        x0, y0, x1, y1 = detection.xyxy_pixels
        cv2.rectangle(visual, (x0, y0), (x1, y1), (0, 255, 255), 2)
        text = f"{detection.class_name} {detection.confidence:.2f}"
        cv2.putText(
            visual,
            text,
            (x0, max(15, y0 - 5)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )
    destination.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(destination), visual):
        raise OSError(f"failed to write diagnostic image: {destination}")


def write_review_manifest(path: Path, records: list[dict[str, Any]]) -> None:
    columns = [
        "image",
        "seed",
        "num_detections",
        "min_conf",
        "max_conf",
        "review_priority",
    ]
    ordered = sorted(
        records,
        key=lambda record: (
            REVIEW_ORDER[record["review_priority"]],
            record["min_conf"] if record["min_conf"] is not None else -1.0,
            record["image"],
        ),
    )
    with path.open("w", encoding="utf-8", newline="") as file_handle:
        writer = csv.DictWriter(file_handle, fieldnames=columns)
        writer.writeheader()
        writer.writerows({column: record[column] for column in columns} for record in ordered)


def empty_seed_stats() -> dict[str, int]:
    return {
        "images": 0,
        "detected": 0,
        "zero_detection": 0,
        "boxes": 0,
        "single_box_images": 0,
        "multi_box_images": 0,
        "low_confidence_detections": 0,
    }


def run(args: argparse.Namespace) -> dict[str, Any]:
    validate_args(args)
    image_paths = discover_images(args.images)
    backend = load_backend(args.weights, args.conf, args.device)
    model_names = validate_model_classes(backend.class_names, args.class_name)

    plan = {
        "images": str(args.images),
        "total_images": len(image_paths),
        "output": str(args.output),
        "diagnostics": str(args.diagnostics),
        "weights": str(args.weights),
        "model_names": model_names,
        "target_class": args.class_name,
        "class_id": 0,
        "confidence_threshold": args.conf,
        "low_confidence_threshold": args.low_conf,
        "device": args.device,
        "dry_run": args.dry_run,
    }
    if args.dry_run:
        print(json.dumps(plan, ensure_ascii=False, indent=2))
        return plan

    invalid_images = validate_images(image_paths)
    if invalid_images:
        raise ValueError(
            f"found {len(invalid_images)} invalid images; refusing partial preannotation: "
            f"{invalid_images[:5]}"
        )

    output_images = args.output / "images"
    output_labels = args.output / "labels"
    output_images.mkdir(parents=True, exist_ok=True)
    output_labels.mkdir(parents=True, exist_ok=True)
    args.diagnostics.mkdir(parents=True, exist_ok=True)

    records: list[dict[str, Any]] = []
    per_seed: dict[str, dict[str, int]] = defaultdict(empty_seed_stats)
    category_counts: Counter[str] = Counter()
    diagnostic_counts: Counter[str] = Counter()
    total_boxes = 0
    invalid_labels = 0
    low_confidence_detections = 0

    results = inference_results(
        backend.model,
        image_paths,
        args.conf,
        args.device,
        args.batch,
    )
    processed = 0
    for image_path, result in zip(image_paths, results, strict=True):
        relative = image_path.relative_to(args.images)
        image_output = output_images / relative
        label_output = output_labels / relative.with_suffix(".txt")
        copy_image(image_path, image_output)

        detections, result_invalid_boxes = detections_from_result(result, args.class_name)
        invalid_labels += result_invalid_boxes
        write_label(label_output, detections)

        seed = seed_name(args.images, image_path)
        confidences = [detection.confidence for detection in detections]
        category = review_category(detections, args.low_conf)
        category_counts[category] += 1
        low_count = sum(confidence < args.low_conf for confidence in confidences)
        low_confidence_detections += low_count
        total_boxes += len(detections)

        seed_stats = per_seed[seed]
        seed_stats["images"] += 1
        seed_stats["boxes"] += len(detections)
        seed_stats["low_confidence_detections"] += low_count
        if detections:
            seed_stats["detected"] += 1
        else:
            seed_stats["zero_detection"] += 1
        if len(detections) == 1:
            seed_stats["single_box_images"] += 1
        elif len(detections) > 1:
            seed_stats["multi_box_images"] += 1

        image_record = {
            "image": str(Path("images") / relative),
            "source_image": str(image_path),
            "seed": seed,
            "status": (
                "MODEL_PREDICTED_NO_OBJECT" if not detections else "MODEL_PREDICTED_OBJECT"
            ),
            "num_detections": len(detections),
            "min_conf": round(min(confidences), 8) if confidences else None,
            "max_conf": round(max(confidences), 8) if confidences else None,
            "review_priority": category,
            "detections": [detection.audit_record() for detection in detections],
        }
        records.append(image_record)

        if diagnostic_counts[category] < args.samples_per_category:
            diagnostic_name = f"{seed}_{image_path.name}"
            save_visualization(
                result.orig_img,
                detections,
                args.diagnostics / category / diagnostic_name,
            )
            diagnostic_counts[category] += 1

        processed += 1
        if processed % 25 == 0 or processed == len(image_paths):
            print(f"processed {processed}/{len(image_paths)}", flush=True)

    images_with_detections = sum(1 for record in records if record["num_detections"] > 0)
    zero_detection_images = len(records) - images_with_detections
    single_box_images = sum(1 for record in records if record["num_detections"] == 1)
    multi_box_images = sum(1 for record in records if record["num_detections"] > 1)

    summary = {
        "total_images": len(records),
        "images_with_detections": images_with_detections,
        "zero_detection_images": zero_detection_images,
        "total_candidate_boxes": total_boxes,
        "single_box_images": single_box_images,
        "multi_box_images": multi_box_images,
        "low_confidence_detections": low_confidence_detections,
        "invalid_images": len(invalid_images),
        "invalid_labels": invalid_labels,
        "review_categories": dict(sorted(category_counts.items())),
    }
    report = {
        "schema_version": 1,
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "ground_truth_status": {
            "machine_generated": True,
            "human_reviewed": False,
            "allowed_for_final_training": False,
        },
        "configuration": {
            "images": str(args.images),
            "output": str(args.output),
            "weights": str(args.weights),
            "weights_sha256": sha256_file(args.weights),
            "model_names": model_names,
            "target_class": args.class_name,
            "class_id": 0,
            "confidence_threshold": args.conf,
            "low_confidence_threshold": args.low_conf,
            "device": args.device,
            "batch": args.batch,
            "image_copy_method": "copy2",
        },
        "summary": summary,
        "per_seed": dict(sorted(per_seed.items())),
        "diagnostic_samples": dict(sorted(diagnostic_counts.items())),
        "images": records,
    }

    write_review_manifest(args.output / "review_manifest.csv", records)
    (args.output / "prelabel_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return report


def main(argv: list[str] | None = None) -> int:
    try:
        args = parse_args(argv)
        run(args)
    except (FileNotFoundError, FileExistsError, OSError, TypeError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
