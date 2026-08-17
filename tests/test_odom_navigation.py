import math
import unittest

from common.odom_navigation import (
    OdomGoal,
    OdomPoseController,
    target_facing_standoff_from_pose,
)


class OdomNavigationTests(unittest.TestCase):
    def test_standoff_uses_measured_target_ray(self):
        goal = target_facing_standoff_from_pose((2.0, 3.0, 1.0), (2.0, 1.0), 0.7)
        self.assertAlmostEqual(goal.x_m, 2.0)
        self.assertAlmostEqual(goal.y_m, 2.3)
        self.assertAlmostEqual(goal.yaw_rad, math.pi / 2.0)

    def test_controller_turns_before_forward_motion(self):
        controller = OdomPoseController()
        controller.set_goal(OdomGoal(0.0, 1.0, math.pi / 2.0))
        intent = controller.update(0.0, 0.0, 0.0)
        self.assertEqual(intent.linear_mps, 0.0)
        self.assertGreater(intent.angular_rps, 0.0)

    def test_controller_never_reverses_when_goal_is_behind(self):
        controller = OdomPoseController()
        controller.set_goal(OdomGoal(-1.0, 0.0, math.pi))
        intent = controller.update(0.0, 0.0, 0.0)
        self.assertEqual(intent.linear_mps, 0.0)
        self.assertNotEqual(intent.angular_rps, 0.0)

    def test_reached_requires_position_and_final_yaw(self):
        controller = OdomPoseController()
        controller.set_goal(OdomGoal(1.0, 2.0, 0.4))
        turning = controller.update(1.0, 2.0, 0.0)
        self.assertFalse(turning.reached)
        self.assertEqual(turning.phase, "FINAL_YAW")
        reached = controller.update(1.0, 2.0, 0.39)
        self.assertTrue(reached.reached)
        self.assertEqual(reached.linear_mps, 0.0)
        self.assertEqual(reached.angular_rps, 0.0)


if __name__ == "__main__":
    unittest.main()
