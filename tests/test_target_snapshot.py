import math
import unittest

import numpy as np

from common.target_snapshot import (
    OdomSearchGuidance,
    create_odom_target_snapshot,
    odom_search_guidance_from_runtime_evidence,
    planar_pose_transform,
    transform_point,
)


def snapshot(t_odom_base=None, base_xyz=(1.0, 2.0, 0.5)):
    return create_odom_target_snapshot(
        task_id="task-7",
        kind="sanmingzhi",
        lock_stamp=100.5,
        base_xyz_old_m=base_xyz,
        t_odom_base_at_lock=(
            planar_pose_transform(2.0, -1.0, math.pi / 2.0)
            if t_odom_base is None
            else t_odom_base
        ),
        confidence=0.9,
        bbox_xyxy=(10.0, 20.0, 30.0, 40.0),
        rgb_stamp=100.1,
        depth_stamp=100.11,
        joint_stamp=100.12,
        sample_count=5,
        position_std_m=(0.01, 0.02, 0.03),
        max_jump_m=0.04,
    )


class OdomTargetSnapshotTests(unittest.TestCase):
    def test_base_lock_is_transformed_into_odom(self):
        result = snapshot()
        np.testing.assert_allclose(result.odom_xyz_m, (0.0, 0.0, 0.5), atol=1e-9)
        self.assertEqual(result.odom_frame, "odom")
        self.assertEqual(result.base_frame, "base_link")

    def test_odom_target_stays_invariant_after_base_motion(self):
        result = snapshot()
        t_odom_base_new = planar_pose_transform(3.0, 2.0, -math.pi / 2.0)

        prediction = result.predict_in_base(t_odom_base_new)
        reconstructed_odom = transform_point(
            t_odom_base_new, prediction.base_xyz_m, "T_odom_base_new"
        )

        np.testing.assert_allclose(reconstructed_odom, result.odom_xyz_m, atol=1e-9)
        self.assertNotEqual(prediction.base_xyz_m, result.base_xyz_old_m)
        self.assertTrue(prediction.prediction_only)
        self.assertFalse(prediction.manipulation_allowed)
        self.assertEqual(prediction.source_frame, "odom")
        self.assertEqual(prediction.target_frame, "base_link")

    def test_old_base_lock_can_be_explicitly_invalidated(self):
        original = snapshot()
        invalid = original.invalidate_old_base_lock("BASE_MOVED_AFTER_OVERVIEW_LOCK")

        self.assertTrue(original.valid)
        self.assertTrue(invalid.valid)
        self.assertFalse(invalid.old_base_lock_valid)
        self.assertEqual(
            invalid.old_base_lock_invalid_reason,
            "BASE_MOVED_AFTER_OVERVIEW_LOCK",
        )
        self.assertEqual(invalid.odom_xyz_m, original.odom_xyz_m)

    def test_serialized_fields_are_named_for_actual_frames(self):
        payload = snapshot().to_dict()

        self.assertEqual(payload["stable_frame"], "odom")
        self.assertEqual(payload["snapshot_type"], "OdomTargetSnapshot")
        self.assertIn("P_odom_object", payload)
        self.assertIn("T_odom_base_at_lock", payload)
        self.assertIn("P_base_object_old", payload)
        self.assertNotIn("P_world_object", payload)

    def test_non_rigid_or_nonfinite_inputs_are_rejected(self):
        bad_transform = np.eye(4)
        bad_transform[0, 0] = 2.0
        with self.assertRaises(ValueError):
            snapshot(t_odom_base=bad_transform)
        with self.assertRaises(ValueError):
            snapshot(base_xyz=(math.nan, 0.0, 1.0))


class OdomSearchGuidanceTests(unittest.TestCase):
    @staticmethod
    def evidence(sample_count=5):
        return {
            "task_id": "item_run_7",
            "kind": "sanmingzhi",
            "overview_lock": {
                "P_odom_object_m": [1.14, 3.21, 1.27],
                "confidence": 0.92,
                "sample_count": sample_count,
                "position_std_m": [0.01, 0.02, 0.03],
                "max_jump_m": 0.04,
            },
        }

    def test_same_task_guidance_has_no_manipulation_coordinate(self):
        guidance = odom_search_guidance_from_runtime_evidence(self.evidence())
        self.assertIsInstance(guidance, OdomSearchGuidance)
        self.assertEqual(guidance.odom_xyz_m, (1.14, 3.21, 1.27))
        self.assertFalse(guidance.old_base_lock_valid)
        self.assertTrue(guidance.prediction_only)
        self.assertFalse(guidance.manipulation_allowed)
        payload = guidance.to_dict()
        self.assertTrue(payload["resume_search_only"])
        self.assertNotIn("P_base_object_old", payload)

    def test_low_quality_resume_evidence_is_rejected(self):
        with self.assertRaises(ValueError):
            odom_search_guidance_from_runtime_evidence(self.evidence(sample_count=4))


if __name__ == "__main__":
    unittest.main()
