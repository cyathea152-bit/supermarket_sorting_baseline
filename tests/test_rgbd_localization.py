import unittest

import numpy as np

from perception.rgbd_localization import (
    CameraIntrinsics,
    DepthConfig,
    RejectReason,
    localize_task_candidates,
    project_pixel_to_camera,
    robust_depth_from_bbox,
    transform_point,
)


class RgbdLocalizationTests(unittest.TestCase):
    def setUp(self):
        self.config = DepthConfig(
            roi_fraction=0.5,
            min_depth_m=0.1,
            max_depth_m=3.0,
            min_valid_pixels=4,
            min_valid_ratio=0.25,
        )

    def test_camera_projection_uses_optical_frame_convention(self):
        intrinsics = CameraIntrinsics(fx=500.0, fy=400.0, cx=320.0, cy=240.0)
        point = project_pixel_to_camera(370.0, 200.0, 2.0, intrinsics)
        np.testing.assert_allclose(point, (0.2, -0.2, 2.0))

    def test_known_homogeneous_transform(self):
        transform = np.eye(4)
        transform[:3, :3] = ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
        transform[:3, 3] = (1.0, 2.0, 3.0)
        np.testing.assert_allclose(transform_point(transform, (2.0, 0.0, 1.0)), (1.0, 4.0, 4.0))

    def test_16uc1_depth_is_converted_from_millimetres(self):
        depth = np.full((20, 20), 800, dtype=np.uint16)
        result = robust_depth_from_bbox(depth, "16UC1", (2, 2, 18, 18), self.config)
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.depth_m, 0.8)
        self.assertEqual(result.reject_reason, RejectReason.NONE)

    def test_32fc1_depth_stays_in_metres_and_mad_rejects_outlier(self):
        depth = np.full((20, 20), 1.25, dtype=np.float32)
        depth[10, 10] = 2.75
        result = robust_depth_from_bbox(depth, "32FC1", (2, 2, 18, 18), self.config)
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.depth_m, 1.25)

    def test_zero_nan_and_inf_are_invalid(self):
        for value in (0.0, np.nan, np.inf):
            with self.subTest(value=value):
                depth = np.full((20, 20), value, dtype=np.float32)
                result = robust_depth_from_bbox(depth, "32FC1", (2, 2, 18, 18), self.config)
                self.assertFalse(result.valid)
                self.assertIsNone(result.depth_m)
                self.assertEqual(result.reject_reason, RejectReason.INVALID_DEPTH)

    def test_out_of_range_depth_has_distinct_reason(self):
        depth = np.full((20, 20), 9.0, dtype=np.float32)
        result = robust_depth_from_bbox(depth, "32FC1", (2, 2, 18, 18), self.config)
        self.assertFalse(result.valid)
        self.assertEqual(result.reject_reason, RejectReason.DEPTH_OUT_OF_RANGE)

    def test_sparse_roi_is_rejected_without_fake_origin(self):
        depth = np.zeros((20, 20), dtype=np.uint16)
        depth[9:11, 9:11] = 900
        result = robust_depth_from_bbox(depth, "16UC1", (2, 2, 18, 18), self.config)
        self.assertFalse(result.valid)
        self.assertIsNone(result.depth_m)
        self.assertEqual(result.reject_reason, RejectReason.INSUFFICIENT_DEPTH_PIXELS)

    def test_task_filtering_localizes_only_matching_class(self):
        detections = [
            {"class_id": 0, "class_name": "kele", "conf": 0.8, "xyxy": (2, 2, 18, 18)},
            {"class_id": 7, "class_name": "pingguo", "conf": 0.9, "xyxy": (2, 2, 18, 18)},
        ]
        result = localize_task_candidates(
            detections,
            "kele",
            np.full((20, 20), 1000, dtype=np.uint16),
            "16UC1",
            CameraIntrinsics(100.0, 100.0, 10.0, 10.0),
            np.eye(4),
            self.config,
        )
        self.assertEqual(result.raw_detection_count, 2)
        self.assertEqual(result.task_detection_count, 1)
        self.assertEqual(len(result.candidates), 1)
        self.assertEqual(result.candidates[0].class_name, "kele")
        self.assertTrue(result.target_valid)

    def test_multiple_same_class_boxes_remain_independent_candidates(self):
        detections = [
            {"class_id": 0, "class_name": "kele", "conf": 0.8, "xyxy": (0, 0, 8, 8)},
            {"class_id": 0, "class_name": "kele", "conf": 0.7, "xyxy": (12, 12, 20, 20)},
        ]
        depth = np.full((20, 20), 1000, dtype=np.uint16)
        depth[12:20, 12:20] = 2000
        result = localize_task_candidates(
            detections,
            "kele",
            depth,
            "16UC1",
            CameraIntrinsics(100.0, 100.0, 10.0, 10.0),
            np.eye(4),
            self.config,
        )
        self.assertEqual(result.task_detection_count, 2)
        self.assertEqual(len(result.candidates), 2)
        self.assertEqual([item.depth_m for item in result.candidates], [1.0, 2.0])

    def test_no_target_does_not_reuse_previous_frame(self):
        depth = np.full((20, 20), 1000, dtype=np.uint16)
        intrinsics = CameraIntrinsics(100.0, 100.0, 10.0, 10.0)
        previous = localize_task_candidates(
            [{"class_id": 0, "class_name": "kele", "conf": 0.8, "xyxy": (2, 2, 18, 18)}],
            "kele", depth, "16UC1", intrinsics, np.eye(4), self.config
        )
        current = localize_task_candidates(
            [{"class_id": 7, "class_name": "pingguo", "conf": 0.9, "xyxy": (2, 2, 18, 18)}],
            "kele", depth, "16UC1", intrinsics, np.eye(4), self.config
        )
        self.assertTrue(previous.target_valid)
        self.assertFalse(current.target_valid)
        self.assertEqual(current.candidates, ())
        self.assertEqual(current.reject_reason, RejectReason.NO_TASK_TARGET)


if __name__ == "__main__":
    unittest.main()
