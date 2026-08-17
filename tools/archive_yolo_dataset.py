#!/usr/bin/env python3
"""Validate, remap, deduplicate, and archive reviewed YOLO datasets."""

import argparse
import hashlib
import json
import math
import shutil
from collections import Counter, defaultdict
from pathlib import Path

from PIL import Image


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
TARGET_NAMES = (
    "kele",
    "sanmingzhi",
    "heweidao",
    "shupian",
    "zhijin",
    "maidong",
    "kouxiangtang",
    "pingguo",
    "chengzi",
)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source",
        action="append",
        type=Path,
        required=True,
        help="reviewed dataset containing images/ and labels/; repeat per source",
    )
    parser.add_argument(
        "--prefer-source",
        type=Path,
        help="reviewed source to keep when duplicate images have different labels",
    )
    parser.add_argument("--output", type=Path, required=True)
    return parser.parse_args()


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def source_names(source: Path) -> tuple[str, ...]:
    candidates = [source / "classes.txt"] + sorted((source / "labels").glob("*/classes.txt"))
    mappings = []
    for path in candidates:
        if path.is_file():
            names = tuple(line.strip() for line in path.read_text().splitlines() if line.strip())
            if names:
                mappings.append((path, names))
    if not mappings:
        raise ValueError(f"no classes.txt found in {source}")
    expected = mappings[0][1]
    for path, names in mappings[1:]:
        if names != expected:
            raise ValueError(f"inconsistent class mapping in {path}")
    if len(expected) != len(TARGET_NAMES) or set(expected) != set(TARGET_NAMES):
        raise ValueError(f"{source} classes must contain exactly {TARGET_NAMES}, got {expected}")
    return expected


def normalized_label(path: Path, names: tuple[str, ...]) -> tuple[str, list[int]]:
    output = []
    class_ids = []
    for line_number, raw_line in enumerate(path.read_text().splitlines(), start=1):
        fields = raw_line.split()
        if not fields:
            continue
        if len(fields) != 5:
            raise ValueError(f"{path}:{line_number}: expected 5 fields")
        try:
            old_class_id = int(fields[0])
            box = [float(value) for value in fields[1:]]
        except ValueError as exc:
            raise ValueError(f"{path}:{line_number}: non-numeric label") from exc
        if old_class_id < 0 or old_class_id >= len(names):
            raise ValueError(f"{path}:{line_number}: class id outside [0, 8]")
        if not all(math.isfinite(value) for value in box):
            raise ValueError(f"{path}:{line_number}: NaN or infinity")
        center_x, center_y, width, height = box
        if not 0.0 <= center_x <= 1.0 or not 0.0 <= center_y <= 1.0:
            raise ValueError(f"{path}:{line_number}: center outside [0, 1]")
        if not 0.0 < width <= 1.0 or not 0.0 < height <= 1.0:
            raise ValueError(f"{path}:{line_number}: invalid box width or height")
        new_class_id = TARGET_NAMES.index(names[old_class_id])
        output.append(f"{new_class_id} {' '.join(fields[1:])}")
        class_ids.append(new_class_id)
    if not output:
        raise ValueError(f"{path}: empty label")
    return "\n".join(output) + "\n", class_ids


def collect(source: Path):
    images_root = source / "images"
    labels_root = source / "labels"
    if not images_root.is_dir() or not labels_root.is_dir():
        raise ValueError(f"{source} must contain images/ and labels/")
    names = source_names(source)
    image_paths = sorted(
        path for path in images_root.rglob("*")
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    )
    label_paths = {
        path.relative_to(labels_root).with_suffix("")
        for path in labels_root.rglob("*.txt") if path.name != "classes.txt"
    }
    image_keys = {path.relative_to(images_root).with_suffix("") for path in image_paths}
    missing = sorted(image_keys - label_paths)
    orphan = sorted(label_paths - image_keys)
    if missing or orphan:
        raise ValueError(f"{source}: missing labels={missing}; orphan labels={orphan}")

    records = []
    for image_path in image_paths:
        relative = image_path.relative_to(images_root)
        label_path = labels_root / relative.with_suffix(".txt")
        try:
            with Image.open(image_path) as image:
                image.verify()
        except Exception as exc:
            raise ValueError(f"invalid image {image_path}: {exc}") from exc
        label_text, class_ids = normalized_label(label_path, names)
        records.append(
            {
                "source": str(source),
                "source_image": str(image_path),
                "source_label": str(label_path),
                "relative": relative,
                "image_sha256": sha256(image_path),
                "label_sha256": hashlib.sha256(label_text.encode()).hexdigest(),
                "label_text": label_text,
                "class_ids": class_ids,
            }
        )
    return records


def ensure_empty(output: Path):
    if output.exists() and any(output.iterdir()):
        raise ValueError(f"output must be absent or empty: {output}")


def archive(sources: list[Path], output: Path, prefer_source: Path | None = None):
    ensure_empty(output)
    preferred = str(prefer_source.resolve()) if prefer_source else None
    records = []
    for source in sources:
        records.extend(collect(source.resolve()))

    by_hash = defaultdict(list)
    for record in records:
        by_hash[record["image_sha256"]].append(record)
    resolutions = {}
    for digest, group in by_hash.items():
        if len({record["label_sha256"] for record in group}) != 1:
            preferred_records = [record for record in group if record["source"] == preferred]
            if len(preferred_records) != 1:
                paths = [record["source_image"] for record in group]
                raise ValueError(f"duplicate image has conflicting labels: {digest}: {paths}")
            resolutions[digest] = preferred_records[0]

    images_output = output / "images"
    labels_output = output / "labels"
    final_paths = set()
    manifest_records = []
    duplicate_index = 0
    class_boxes = Counter()
    class_images = Counter()
    for digest, group in sorted(by_hash.items(), key=lambda item: item[1][0]["source_image"]):
        if len(group) > 1:
            duplicate_index += 1
            duplicate_group = f"duplicate_{duplicate_index:03d}"
        else:
            duplicate_group = None
        kept_record = resolutions.get(digest, group[0])
        relative = kept_record["relative"]
        final_image = images_output / relative
        final_label = labels_output / relative.with_suffix(".txt")
        final_key = str(relative.with_suffix(""))
        if final_key in final_paths:
            raise ValueError(f"final filename collision: {relative}")
        final_paths.add(final_key)
        final_image.parent.mkdir(parents=True, exist_ok=True)
        final_label.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(kept_record["source_image"], final_image)
        final_label.write_text(kept_record["label_text"])
        ids = set(kept_record["class_ids"])
        class_boxes.update(kept_record["class_ids"])
        class_images.update(ids)
        for record in group:
            manifest_records.append(
                {
                    "source": record["source"],
                    "source_image": record["source_image"],
                    "source_label": record["source_label"],
                    "image_sha256": digest,
                    "duplicate_group": duplicate_group,
                    "kept": record is kept_record,
                    "final_image": str(final_image),
                    "conflict_resolution": (
                        "preferred_reviewed_source" if digest in resolutions else None
                    ),
                }
            )

    summary = {
        "source_images": len(records),
        "duplicate_images": len(records) - len(by_hash),
        "unique_images": len(by_hash),
        "total_boxes": sum(class_boxes.values()),
        "class_distribution": {
            name: {"images": class_images[class_id], "boxes": class_boxes[class_id]}
            for class_id, name in enumerate(TARGET_NAMES)
        },
    }
    manifest = {
        "target_names": {str(index): name for index, name in enumerate(TARGET_NAMES)},
        "summary": summary,
        "records": manifest_records,
    }
    manifest_path = output / "dataset_merge_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    return summary, manifest_path


def main():
    args = parse_args()
    try:
        summary, manifest_path = archive(
            args.source, args.output.resolve(), args.prefer_source
        )
    except ValueError as exc:
        raise SystemExit(f"archive failed: {exc}") from exc
    print(json.dumps(summary, indent=2))
    print(f"manifest: {manifest_path}")


if __name__ == "__main__":
    main()
