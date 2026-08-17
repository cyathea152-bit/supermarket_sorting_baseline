import pathlib
import unittest


class R15NodeSafetyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = pathlib.Path(__file__).resolve().parents[1]
        cls.source = (root / "random_target_search.py").read_text(encoding="utf-8")
        cls.supervisor_source = (root / "base_command_supervisor.py").read_text(
            encoding="utf-8"
        )

    def test_node_has_no_arm_gripper_spine_or_delivery_command_topic(self):
        prohibited = (
            "/right_arm_forward_position_controller/commands",
            "/left_arm_forward_position_controller/commands",
            "/spine_forward_position_controller/commands",
            "/delivery",
        )
        for topic in prohibited:
            with self.subTest(topic=topic):
                self.assertNotIn(topic, self.source)

    def test_node_does_not_call_ik_or_grasp(self):
        self.assertNotIn("inverse_kinematics", self.source)
        self.assertNotIn("GRIP_CLOSE", self.source)
        self.assertIn('"arm_motion_allowed": False', self.source)

    def test_near_snapshot_serializes_all_measured_frames(self):
        self.assertIn('"P_camera_near": result.camera_xyz_m', self.source)
        self.assertIn('"P_base_near": result.base_xyz_m', self.source)
        self.assertIn(
            '"P_odom_near": self.near_snapshot.odom_xyz_m', self.source
        )

    def test_only_base_and_head_command_publishers_exist(self):
        self.assertIn('"/baseline/cmd_vel_desired"', self.source)
        self.assertNotIn('Twist, "/cmd_vel"', self.source)
        self.assertIn('"/head_forward_position_controller/commands"', self.source)

    def test_near_failure_switches_safe_points_without_creeping(self):
        self.assertIn("safe head scan exhausted", self.source)
        self.assertIn("same validated standoff", self.source)
        self.assertNotIn("CREEP_SPEED", self.source)

    def test_r15_failure_does_not_return_to_far_overview(self):
        r15_setup = self.source.split("self.r15_observations =", 1)[1].split(
            "selected =", 1
        )[0]
        self.assertNotIn("FIXED_SEARCH_OBSERVATIONS", r15_setup)
        self.assertIn("target_aligned_midrange_pan_pos", r15_setup)
        self.assertIn("target_aligned_midrange_pan_neg", r15_setup)

    def test_search_scans_in_place_before_legacy_route(self):
        setup = self.source.split("local_scans =", 1)[1].split(
            "self.get_logger().info", 1
        )[0]
        self.assertIn("task_start_scan_", setup)
        self.assertIn("(origin,)", setup)
        self.assertIn("(start,) + local_scans + FIXED_SEARCH_OBSERVATIONS", setup)

    def test_no_target_frame_starts_search_timeout(self):
        callback = self.source.split("def localization_cb", 1)[1].split(
            "def observe_near_field", 1
        )[0]
        self.assertLess(
            callback.index("self.search.note_vision_frame(now)"),
            callback.index('payload.get("target_valid", False)'),
        )

    def test_logger_severity_is_not_selected_dynamically(self):
        self.assertNotIn("get_logger().info if", self.supervisor_source)
        self.assertIn("self.get_logger().info(message)", self.supervisor_source)
        self.assertIn("self.get_logger().warning(message)", self.supervisor_source)

    def test_only_supervisor_owns_final_cmd_vel(self):
        self.assertIn('Twist, "/cmd_vel"', self.supervisor_source)
        self.assertIn('"/baseline/cmd_vel_desired"', self.supervisor_source)


if __name__ == "__main__":
    unittest.main()
