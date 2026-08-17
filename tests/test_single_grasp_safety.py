import pathlib
import unittest


class SingleGraspSafetyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = pathlib.Path(__file__).resolve().parents[1]
        cls.source = (root / "tools" / "execute_single_grasp.py").read_text(
            encoding="utf-8"
        )

    def test_never_publishes_left_arm(self):
        self.assertNotIn("/left_arm_forward_position_controller/commands", self.source)

    def test_final_base_topic_is_not_owned(self):
        self.assertIn('"/baseline/cmd_vel_desired"', self.source)
        self.assertNotIn('Twist, "/cmd_vel"', self.source)

    def test_all_ik_is_planned_before_arm_state(self):
        plan_index = self.source.index("self.plan = plan_right_arm_grasp")
        transition_index = self.source.index('self.transition("OPEN")')
        self.assertLess(plan_index, transition_index)

    def test_grasp_is_not_confirmed_by_command_or_fk_alone(self):
        self.assertIn('"grasp_confirmed": False', self.source)
        self.assertIn('"vision_carry_verification": "PENDING"', self.source)

    def test_execution_uses_pose_drift_and_sustained_velocity_gates(self):
        self.assertIn("MAX_BASE_TRANSLATION_M = 0.012", self.source)
        self.assertIn("MAX_BASE_YAW_RAD = 0.020", self.source)
        self.assertIn("EMERGENCY_BASE_MOTION_S = 0.20", self.source)
        self.assertIn("BASE_POSE_DRIFT_DURING_MANIPULATION", self.source)
        self.assertIn("SUSTAINED_BASE_VELOCITY_DURING_MANIPULATION", self.source)

    def test_abort_latches_measured_arm_before_publisher_disappears(self):
        self.assertIn("self.command_joints = self.joints.copy()", self.source)
        self.assertIn("self.failure_hold_until = self.now() + 1.0", self.source)
        self.assertIn("self.max_postclose_joint_speed = 0.12", self.source)


if __name__ == "__main__":
    unittest.main()
