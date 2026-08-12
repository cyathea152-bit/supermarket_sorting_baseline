import tempfile
import unittest
from pathlib import Path

from tools.prelabel_yolo_dataset import (
    Detection,
    REVIEW_LOW,
    REVIEW_MULTIPLE,
    REVIEW_NORMAL,
    REVIEW_ZERO,
    discover_images,
    parse_args,
    review_category,
    valid_yolo_box,
    validate_model_classes,
    write_label,
)


def make_detection(confidence: float = 0.8) -> Detection:
    return Detection(
        class_id=0,
        class_name="kele",
        confidence=confidence,
        cx=0.5,
        cy=0.5,
        width=0.25,
        height=0.5,
        xyxy_pixels=(10, 20, 30, 60),
    )


class ModelClassValidationTests(unittest.TestCase):
    def test_accepts_kele_as_class_zero(self):
        self.assertEqual(validate_model_classes({0: "kele"}, "kele"), {0: "kele"})

    def test_rejects_a_different_class_zero(self):
        with self.assertRaisesRegex(ValueError, "refusing to remap"):
            validate_model_classes({0: "shupian", 1: "kele"}, "kele")


class ArgumentParsingTests(unittest.TestCase):
    def test_default_batch_is_safe_for_limited_vram(self):
        args = parse_args(
            [
                "--images",
                "images",
                "--output",
                "preannotated",
                "--weights",
                "kele.pt",
                "--class-name",
                "kele",
            ]
        )
        self.assertEqual(args.batch, 1)


class LabelValidationTests(unittest.TestCase):
    def test_accepts_valid_normalized_box(self):
        self.assertTrue(valid_yolo_box(0.5, 0.5, 1.0, 0.01))

    def test_rejects_zero_size_or_out_of_range_box(self):
        self.assertFalse(valid_yolo_box(0.5, 0.5, 0.0, 0.2))
        self.assertFalse(valid_yolo_box(1.01, 0.5, 0.2, 0.2))

    def test_empty_detection_list_creates_empty_label(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            label = Path(temporary_directory) / "seed_001" / "000001.txt"
            write_label(label, [])
            self.assertEqual(label.read_text(encoding="utf-8"), "")

    def test_detection_writes_yolo_class_zero(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            label = Path(temporary_directory) / "000001.txt"
            write_label(label, [make_detection()])
            fields = label.read_text(encoding="utf-8").split()
            self.assertEqual(fields[0], "0")
            self.assertEqual(len(fields), 5)


class ReviewPriorityTests(unittest.TestCase):
    def test_zero_detection_has_highest_category(self):
        self.assertEqual(review_category([], 0.4), REVIEW_ZERO)

    def test_low_confidence_precedes_multiple_category(self):
        detections = [make_detection(0.3), make_detection(0.9)]
        self.assertEqual(review_category(detections, 0.4), REVIEW_LOW)

    def test_multiple_and_normal_categories(self):
        self.assertEqual(
            review_category([make_detection(), make_detection()], 0.4),
            REVIEW_MULTIPLE,
        )
        self.assertEqual(review_category([make_detection()], 0.4), REVIEW_NORMAL)


class ImageDiscoveryTests(unittest.TestCase):
    def test_recursively_discovers_seed_images_in_sorted_order(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            first = root / "seed_001" / "000001.jpg"
            second = root / "seed_002" / "000002.png"
            first.parent.mkdir(parents=True)
            second.parent.mkdir(parents=True)
            first.touch()
            second.touch()

            self.assertEqual(discover_images(root), [first, second])

    def test_rejects_duplicate_label_destinations(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            seed = root / "seed_001"
            seed.mkdir(parents=True)
            (seed / "000001.jpg").touch()
            (seed / "000001.png").touch()

            with self.assertRaisesRegex(ValueError, "duplicate label destination"):
                discover_images(root)


if __name__ == "__main__":
    unittest.main()
