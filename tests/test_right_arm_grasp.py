import unittest

import numpy as np

from common.right_arm_grasp import GraspGeometry, plan_right_arm_grasp


class RightArmGraspPlanTests(unittest.TestCase):
    def test_live_scale_close_lock_has_complete_fk_checked_plan(self):
        plan = plan_right_arm_grasp(
            (0.8285557347, -0.0042762171, 0.9280143948),
            slide_position_m=0.3565,
            current_arm_joints_rad=np.zeros(6),
        )
        self.assertEqual(
            [point.name for point in plan.all_waypoints],
            ["pregrasp", "feed_1", "feed_2", "feed_3", "lift", "carry_retract"],
        )
        self.assertTrue(all(point.position_error_m < 0.008 for point in plan.all_waypoints))
        self.assertGreater(plan.object_center_base_m[0], 0.8285)

    def test_unreachable_target_is_rejected_before_execution(self):
        with self.assertRaises(ValueError):
            plan_right_arm_grasp(
                (2.0, 0.0, 0.95),
                slide_position_m=0.35,
                current_arm_joints_rad=np.zeros(6),
            )

    def test_geometry_requires_monotonic_feed(self):
        with self.assertRaises(ValueError):
            GraspGeometry(feed_offsets_m=(-0.05, -0.10, 0.0))


if __name__ == "__main__":
    unittest.main()
