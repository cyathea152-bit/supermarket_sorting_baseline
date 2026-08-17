#!/usr/bin/env python3
"""Train and validate an Ultralytics YOLO detector with dataset preflight checks."""

import argparse
import csv
import json
from pathlib import Path


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path("datasets/supermarket.yaml"))
    parser.add_argument(
        "--model",
        default="yolov8n.pt",
        help=(
            "base checkpoint (default: yolov8n.pt, compatible with the Client's "
            "Ultralytics 8.0.196)"
        ),
    )
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default="0")
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--project", type=Path, default=Path("runs/detect"))
    parser.add_argument("--name", default="supermarket")
    return parser.parse_args()


def resolve_dataset_root(data_path: Path, config: dict) -> Path:
    root = Path(config.get("path", data_path.parent))
    if not root.is_absolute():
        root = data_path.parent / root
    return root.resolve()


def names_from_config(config: dict) -> dict[int, str]:
    names = config.get("names")
    if isinstance(names, dict):
        return {int(class_id): str(name) for class_id, name in names.items()}
    if isinstance(names, list):
        return {class_id: str(name) for class_id, name in enumerate(names)}
    raise ValueError("dataset YAML names must be a mapping or list")


def validate_dataset(data_path: Path):
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required to read the dataset configuration") from exc

    if not data_path.is_file():
        raise ValueError(f"dataset YAML not found: {data_path}")
    config = yaml.safe_load(data_path.read_text())
    if not isinstance(config, dict):
        raise ValueError(f"invalid dataset YAML: {data_path}")
    names = names_from_config(config)
    if not names:
        raise ValueError("dataset YAML contains no classes")
    root = resolve_dataset_root(data_path, config)

    split_counts = {}
    total_boxes = 0
    for split in ("train", "val", "test"):
        relative_images = config.get(split)
        if not relative_images:
            raise ValueError(f"dataset YAML is missing '{split}'")
        images_dir = root / str(relative_images)
        if not images_dir.is_dir():
            raise ValueError(f"{split} image directory not found: {images_dir}")
        image_paths = [
            path
            for path in images_dir.rglob("*")
            if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
        ]
        if not image_paths:
            raise ValueError(f"{split} has no images: {images_dir}")

        # Standard YOLO layout: replace the first images path component with labels.
        labels_dir = root / "labels" / split
        labeled_images = 0
        boxes = 0
        for image_path in image_paths:
            relative = image_path.relative_to(images_dir).with_suffix(".txt")
            label_path = labels_dir / relative
            if not label_path.is_file():
                raise ValueError(
                    f"missing reviewed label for {image_path}; negative images must "
                    f"have an explicitly created empty label file at {label_path}"
                )
            lines = [line.strip() for line in label_path.read_text().splitlines() if line.strip()]
            for line in lines:
                fields = line.split()
                if len(fields) != 5:
                    raise ValueError(f"invalid YOLO label row in {label_path}: {line!r}")
                try:
                    class_id = int(fields[0])
                    box = [float(value) for value in fields[1:]]
                except ValueError as exc:
                    raise ValueError(f"non-numeric YOLO label in {label_path}") from exc
                if class_id not in names:
                    raise ValueError(f"unknown class id {class_id} in {label_path}")
                if any(value < 0.0 or value > 1.0 for value in box):
                    raise ValueError(f"non-normalized bounding box in {label_path}")
                if box[2] <= 0.0 or box[3] <= 0.0:
                    raise ValueError(f"non-positive box size in {label_path}")
            if lines:
                labeled_images += 1
                boxes += len(lines)
        if boxes == 0:
            raise ValueError(f"{split} contains no real bounding-box annotations")
        split_counts[split] = {
            "images": len(image_paths),
            "positive_images": labeled_images,
            "boxes": boxes,
        }
        total_boxes += boxes
    return names, split_counts, total_boxes


def best_epoch_and_losses(results_csv: Path):
    if not results_csv.is_file():
        return {}
    with results_csv.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        return {}
    rows = [{key.strip(): value for key, value in row.items()} for row in rows]
    score_key = next(
        (key for key in rows[0] if "mAP50-95" in key),
        next((key for key in rows[0] if key == "fitness"), None),
    )
    if score_key is None:
        best_row = rows[-1]
    else:
        best_row = max(rows, key=lambda row: float(row.get(score_key) or "-inf"))
    report = {"best_epoch": int(float(best_row.get("epoch", len(rows) - 1)))}
    for key, value in best_row.items():
        if "loss" in key and value not in (None, ""):
            report[key] = float(value)
    return report


def json_metrics(metrics) -> dict:
    output = {}
    for key, value in getattr(metrics, "results_dict", {}).items():
        try:
            output[str(key)] = float(value)
        except (TypeError, ValueError):
            output[str(key)] = str(value)
    return output


def per_class_metrics(metrics, names: dict[int, str]) -> dict:
    output = {}
    box = getattr(metrics, "box", None)
    if box is None:
        return output
    for class_id, name in names.items():
        output[name] = {
            "precision": float(box.p[class_id]),
            "recall": float(box.r[class_id]),
            "mAP50": float(box.ap50[class_id]),
            "mAP50-95": float(box.ap[class_id]),
        }
    return output


def confusion_matrix(metrics):
    matrix = getattr(getattr(metrics, "confusion_matrix", None), "matrix", None)
    if matrix is None:
        return []
    return [[int(value) for value in row] for row in matrix.tolist()]


def main():
    args = parse_args()
    data_path = args.data.expanduser().resolve()
    try:
        names, split_counts, total_boxes = validate_dataset(data_path)
    except (RuntimeError, ValueError) as exc:
        raise SystemExit(f"dataset preflight failed: {exc}") from exc

    print(f"dataset classes: {names}")
    print(f"dataset counts: {split_counts}; total boxes={total_boxes}")

    import torch
    from ultralytics import YOLO

    original_load = torch.load

    def compatible_load(*load_args, **load_kwargs):
        # Required by PyTorch >=2.6 with the trusted Ultralytics checkpoint format.
        load_kwargs.setdefault("weights_only", False)
        return original_load(*load_args, **load_kwargs)

    torch.load = compatible_load
    try:
        model = YOLO(args.model)
        model.train(
            data=str(data_path),
            imgsz=args.imgsz,
            epochs=args.epochs,
            batch=args.batch,
            device=args.device,
            workers=args.workers,
            project=str(args.project),
            name=args.name,
            exist_ok=True,
        )
        run_dir = args.project.expanduser().resolve() / args.name
        best_path = run_dir / "weights" / "best.pt"
        if not best_path.is_file():
            raise RuntimeError(f"training did not produce {best_path}")
        best_model = YOLO(str(best_path))
        validation = best_model.val(data=str(data_path), split="val", device=args.device)
        test = best_model.val(
            data=str(data_path),
            split="test",
            device=args.device,
            plots=True,
            project=str(args.project),
            name=f"{args.name}_test",
            exist_ok=True,
        )
    finally:
        torch.load = original_load

    report = {
        "data": str(data_path),
        "classes": names,
        "dataset": split_counts,
        "configuration": {
            "model": args.model,
            "imgsz": args.imgsz,
            "epochs": args.epochs,
            "batch": args.batch,
            "device": args.device,
        },
        "best_checkpoint": str(best_path),
        "model_names": {str(key): value for key, value in best_model.names.items()},
        "validation": json_metrics(validation),
        "test": {
            "overall": json_metrics(test),
            "per_class": per_class_metrics(test, names),
            "confusion_matrix": confusion_matrix(test),
            "results_directory": str(getattr(test, "save_dir", "")),
        },
    }
    report.update(best_epoch_and_losses(run_dir / "results.csv"))
    report_path = run_dir / "training_report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n")
    print(f"best checkpoint: {best_path}")
    print(f"machine-readable report: {report_path}")


if __name__ == "__main__":
    main()
