import json
import unittest

from perception.target_selector import (
    DetectionCandidate,
    current_task_target,
    filter_task_candidates,
    parse_task_targets,
    select_target,
)


VALID_NAMES = {
    "kele",
    "sanmingzhi",
    "heweidao",
    "shupian",
    "zhijin",
    "maidong",
    "kouxiangtang",
    "pingguo",
    "chengzi",
}


def detection(class_name, confidence):
    return DetectionCandidate(class_name, confidence, (10, 20, 30, 40))


class TargetSelectorTests(unittest.TestCase):
    def test_parses_first_target_from_real_task_shape(self):
        payload = json.dumps(
            {
                "schema_version": 1,
                "run_prefix": "run_test",
                "count": 2,
                "targets": [
                    {"id": "item_01", "kind": "pingguo"},
                    {"id": "item_02", "kind": "kele"},
                ],
            }
        )

        targets = parse_task_targets(payload)

        self.assertEqual(len(targets), 2)
        self.assertEqual(current_task_target(payload), targets[0])
        self.assertEqual(targets[0].kind, "pingguo")

    def test_filters_strictly_to_task_kind(self):
        result = select_target(
            "pingguo",
            [detection("kele", 0.99), detection("pingguo", 0.32), detection("chengzi", 0.8)],
            VALID_NAMES,
        )

        self.assertEqual([item.class_name for item in result.matching], ["pingguo"])
        self.assertEqual(result.selected.class_name, "pingguo")

    def test_selects_highest_confidence_only_within_matching_class(self):
        result = select_target(
            "kele",
            [detection("kele", 0.6), detection("kele", 0.9), detection("shupian", 0.99)],
            VALID_NAMES,
        )

        self.assertEqual(result.selected.confidence, 0.9)
        self.assertEqual(result.selected.class_name, "kele")

    def test_returns_none_when_valid_kind_has_no_match(self):
        result = select_target(
            "kouxiangtang",
            [detection("kele", 0.9), detection("maidong", 0.8), detection("pingguo", 0.7)],
            VALID_NAMES,
        )

        self.assertEqual(result.status, "no_match")
        self.assertIsNone(result.selected)

    def test_rejects_unsupported_and_empty_kinds(self):
        for task_kind in ("unknown_product", "", None):
            with self.subTest(task_kind=task_kind):
                result = select_target(task_kind, [detection("kele", 0.9)], VALID_NAMES)
                self.assertEqual(result.status, "unsupported_kind")
                self.assertIsNone(result.selected)

    def test_empty_detections_select_nothing(self):
        result = select_target("kele", [], VALID_NAMES)

        self.assertEqual(result.status, "no_match")
        self.assertIsNone(result.selected)

    def test_multiple_same_class_detections_are_all_candidates(self):
        detections = [
            detection("kele", 0.6),
            detection("kele", 0.9),
            detection("shupian", 0.99),
        ]
        candidates = filter_task_candidates("kele", detections, VALID_NAMES)
        self.assertEqual(len(candidates), 2)
        self.assertEqual([item.confidence for item in candidates], [0.6, 0.9])

    def test_no_target_frame_returns_no_candidates(self):
        previous = filter_task_candidates(
            "kele", [detection("kele", 0.9)], VALID_NAMES
        )
        current = filter_task_candidates(
            "kele", [detection("shupian", 0.99)], VALID_NAMES
        )
        self.assertEqual(len(previous), 1)
        self.assertEqual(current, ())


if __name__ == "__main__":
    unittest.main()
