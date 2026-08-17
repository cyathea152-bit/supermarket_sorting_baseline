#!/usr/bin/env python3
"""Split a reviewed YOLO dataset by scene into train/val/test sets."""

import argparse
import hashlib
import json
import math
import random
import shutil
from collections import Counter, defaultdict
from pathlib import Path


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
SPLITS = ("train", "val", "test")


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Copy a YOLO dataset into train/val/test sets without placing frames "
            "from one scene (for example one simulator seed) in different sets."
        )
    )
    parser.add_argument(
        "--source",
        type=Path,
        required=True,
        help="source containing images/<scene>/ and labels/<scene>/",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("datasets/supermarket"),
        help="output YOLO dataset directory (default: datasets/supermarket)",
    )
    parser.add_argument(
        "--seed", type=int, default=42, help="fixed split random seed (default: 42)"
    )
    return parser.parse_args()


def validate_label(path: Path):
    """Reject malformed annotations and return the class ids."""
    class_ids = []
    for line_number, raw_line in enumerate(path.read_text().splitlines(), start=1):
        line = raw_line.strip()
        if not line:
            continue
        fields = line.split()
        if len(fields) != 5:
            raise ValueError(f"{path}:{line_number}: expected 5 fields")
        try:
            class_id = int(fields[0])
            values = [float(value) for value in fields[1:]]
        except ValueError as exc:
            raise ValueError(f"{path}:{line_number}: non-numeric YOLO label") from exc
        if class_id < 0:
            raise ValueError(f"{path}:{line_number}: class id must be non-negative")
        if class_id > 8:
            raise ValueError(f"{path}:{line_number}: class id must be in [0, 8]")
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"{path}:{line_number}: NaN or infinity")
        if any(value < 0.0 or value > 1.0 for value in values):
            raise ValueError(
                f"{path}:{line_number}: box coordinates must be normalized to [0, 1]"
            )
        if values[2] <= 0.0 or values[3] <= 0.0:
            raise ValueError(f"{path}:{line_number}: box width/height must be positive")
        class_ids.append(class_id)
    if not class_ids:
        raise ValueError(f"{path}: empty label")
    return class_ids


def sha256(path: Path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def collect_scene_pairs(source: Path):
    images_root = source / "images"
    labels_root = source / "labels"
    if not images_root.is_dir() or not labels_root.is_dir():
        raise ValueError(f"{source} must contain images/ and labels/ directories")

    scenes = defaultdict(list)
    image_paths = sorted(
        path
        for path in images_root.rglob("*")
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    )
    if not image_paths:
        raise ValueError(f"no images found below {images_root}")

    for image_path in image_paths:
        relative = image_path.relative_to(images_root)
        if len(relative.parts) < 2:
            raise ValueError(
                f"{image_path} has no scene directory; put frames under "
                "images/seed_NNN/ so adjacent frames cannot leak across splits"
            )
        label_path = labels_root / relative.with_suffix(".txt")
        if not label_path.is_file():
            raise ValueError(
                f"missing reviewed label for {image_path}: expected {label_path}. "
                "Create an empty txt only after confirming the image is negative."
            )
        class_ids = validate_label(label_path)
        scenes[relative.parts[0]].append(
            (image_path, label_path, relative, class_ids, sha256(image_path))
        )

    if len(scenes) < 3:
        raise ValueError("at least three independently captured scene directories are required")
    return scenes


def assign_scenes(scenes, seed):
    rng = random.Random(seed)
    scene_names = list(scenes)
    rng.shuffle(scene_names)
    scene_names.sort(key=lambda name: len(scenes[name]), reverse=True)

    total = sum(len(items) for items in scenes.values())
    targets = {"train": total * 0.8, "val": total * 0.1, "test": total * 0.1}
    assignments = {split: [] for split in SPLITS}
    counts = {split: 0 for split in SPLITS}

    # Seed all splits so a small but valid dataset cannot get an empty val/test set.
    initial_splits = ("train", "val", "test")
    for scene_name, split in zip(scene_names[:3], initial_splits):
        assignments[split].append(scene_name)
        counts[split] += len(scenes[scene_name])

    for scene_name in scene_names[3:]:
        split = min(SPLITS, key=lambda item: counts[item] / targets[item])
        assignments[split].append(scene_name)
        counts[split] += len(scenes[scene_name])
    return assignments, counts


def ensure_empty_destination(output: Path):
    existing = []
    for split in SPLITS:
        for kind in ("images", "labels"):
            directory = output / kind / split
            if directory.is_dir():
                existing.extend(path for path in directory.iterdir() if path.name != ".gitkeep")
    if existing:
        raise ValueError(
            f"{output} already contains split data; use a new/empty output directory"
        )


def copy_split(scenes, assignments, output: Path):
    manifest = {}
    seen_hashes = {}
    for split in SPLITS:
        class_boxes = Counter()
        image_records = []
        image_output = output / "images" / split
        label_output = output / "labels" / split
        image_output.mkdir(parents=True, exist_ok=True)
        label_output.mkdir(parents=True, exist_ok=True)
        for scene_name in assignments[split]:
            for image_path, label_path, relative, class_ids, image_hash in scenes[scene_name]:
                if image_hash in seen_hashes:
                    raise ValueError(
                        f"duplicate image across splits: {image_path} and "
                        f"{seen_hashes[image_hash]}"
                    )
                seen_hashes[image_hash] = image_path
                flattened_stem = "__".join(relative.with_suffix("").parts)
                output_image = image_output / f"{flattened_stem}{image_path.suffix.lower()}"
                output_label = label_output / f"{flattened_stem}.txt"
                if output_image.exists() or output_label.exists():
                    raise ValueError(f"destination collision for {relative}")
                shutil.copy2(image_path, output_image)
                shutil.copy2(label_path, output_label)
                class_boxes.update(class_ids)
                image_records.append(
                    {
                        "file": output_image.name,
                        "scene": scene_name,
                        "image_sha256": image_hash,
                        "boxes": len(class_ids),
                    }
                )
        manifest[split] = {
            "scenes": assignments[split],
            "image_count": len(image_records),
            "box_count": sum(class_boxes.values()),
            "per_class_box_counts": {
                str(class_id): class_boxes[class_id] for class_id in range(9)
            },
            "images": image_records,
        }
    manifest["leakage_audit"] = {
        "duplicate_image_across_splits": 0,
        "scene_crossing_splits": 0,
        "result": "PASS",
    }
    return manifest


def main():
    args = parse_args()
    source = args.source.expanduser().resolve()
    output = args.output.expanduser().resolve()
    ensure_empty_destination(output)
    scenes = collect_scene_pairs(source)
    assignments, counts = assign_scenes(scenes, args.seed)
    manifest = copy_split(scenes, assignments, output)
    manifest["random_seed"] = args.seed
    manifest["source"] = str(source)
    manifest_path = output / "split_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")

    total = sum(counts.values())
    for split in SPLITS:
        percentage = 100.0 * counts[split] / total
        print(
            f"{split}: {counts[split]} images ({percentage:.1f}%), "
            f"scenes={assignments[split]}"
        )
    print(f"manifest: {manifest_path}")


if __name__ == "__main__":
    main()
