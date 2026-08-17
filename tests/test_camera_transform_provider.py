import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from kinematics.mmk2_fk import MMK2FK
from perception.camera_transform_provider import (
    CameraTransformError,
    compute_base_to_camera,
    compute_from_joint_positions,
    inverse_transform,
)


def rotation_error(left, right):
    relative = Rotation.from_matrix(left).inv() * Rotation.from_matrix(right)
    return float(relative.magnitude())


class CameraTransformProviderTests(unittest.TestCase):
    def assert_valid_transform(self, transform):
        self.assertEqual(transform.shape, (4, 4))
        self.assertTrue(np.all(np.isfinite(transform)))
        rotation = transform[:3, :3]
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-9)
        self.assertAlmostEqual(float(np.linalg.det(rotation)), 1.0, places=9)
        np.testing.assert_allclose(transform[3], (0.0, 0.0, 0.0, 1.0))

    def test_zero_configuration_is_valid(self):
        self.assert_valid_transform(compute_base_to_camera(0.0, 0.0, 0.0))

    def test_each_joint_changes_the_transform(self):
        baseline = compute_base_to_camera(0.0, 0.0, 0.0)
        for changed in (
            compute_base_to_camera(0.1, 0.0, 0.0),
            compute_base_to_camera(0.0, 0.2, 0.0),
            compute_base_to_camera(0.0, 0.0, -0.2),
        ):
            self.assert_valid_transform(changed)
            self.assertFalse(np.allclose(changed, baseline))

    def test_combined_joints_are_valid(self):
        self.assert_valid_transform(compute_base_to_camera(0.13, -0.27, -0.61))

    def test_missing_joint_is_rejected(self):
        with self.assertRaisesRegex(CameraTransformError, "head_pitch_joint"):
            compute_from_joint_positions(
                {"slide_joint": 0.0, "head_yaw_joint": 0.0}
            )

    def test_nan_and_inf_are_rejected(self):
        for values in (
            (np.nan, 0.0, 0.0),
            (0.0, np.inf, 0.0),
            (0.0, 0.0, -np.inf),
        ):
            with self.assertRaises(CameraTransformError):
                compute_base_to_camera(*values)

    def test_inverse_consistency(self):
        transform = compute_base_to_camera(0.2, 0.31, -0.44)
        inverse = inverse_transform(transform)
        np.testing.assert_allclose(transform @ inverse, np.eye(4), atol=1e-9)
        np.testing.assert_allclose(inverse @ transform, np.eye(4), atol=1e-9)

    def test_matches_legacy_mujoco_fk(self):
        legacy = MMK2FK()
        legacy.set_base_pose((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        cases = (
            (0.0, 0.0, 0.0),
            (0.1, 0.0, 0.0),
            (0.0, 0.25, 0.0),
            (0.0, 0.0, -0.5),
            (0.17, -0.33, -0.71),
        )
        for slide, yaw, pitch in cases:
            with self.subTest(slide=slide, yaw=yaw, pitch=pitch):
                legacy.set_slide_joint(slide)
                legacy.set_head_joints((yaw, pitch))
                position, quaternion_wxyz = legacy.get_head_camera_pose()
                legacy_rotation = Rotation.from_quat(
                    (
                        quaternion_wxyz[1],
                        quaternion_wxyz[2],
                        quaternion_wxyz[3],
                        quaternion_wxyz[0],
                    )
                ).as_matrix()
                current = compute_base_to_camera(slide, yaw, pitch)
                np.testing.assert_allclose(current[:3, 3], position, atol=1e-9)
                self.assertLess(
                    rotation_error(current[:3, :3], legacy_rotation), 1e-9
                )


if __name__ == "__main__":
    unittest.main()
