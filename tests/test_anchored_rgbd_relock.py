import unittest

import numpy as np

from perception.anchored_rgbd_relock import (
    AnchoredRelockConfig,
    MultiFrameAnchoredRelock,
    anchored_depth_observation,
)
from perception.rgbd_localization import CameraIntrinsics


class AnchoredRgbdRelockTests(unittest.TestCase):
    def setUp(self):
        self.intrinsics = CameraIntrinsics(100.0, 100.0, 50.0, 40.0)
        self.depth = np.zeros((80, 100), dtype=np.uint16)
        self.depth[20:60, 38:62] = 1000
        self.kwargs = {
            "odom_anchor_xyz_m": (0.0, 0.0, 1.0),
            "t_odom_base": np.eye(4),
            "t_base_camera": np.eye(4),
            "intrinsics": self.intrinsics,
            "depth_image": self.depth,
            "depth_encoding": "16UC1",
            "prior_bbox_xyxy": (40.0, 20.0, 60.0, 60.0),
            "prior_camera_depth_m": 1.0,
        }

    def test_fresh_depth_reassociates_to_odom_anchor(self):
        result = anchored_depth_observation(**self.kwargs)
        self.assertTrue(result.valid)
        self.assertLess(result.world_residual_m, 0.02)
        self.assertEqual(result.predicted_pixel_uv, (50.0, 40.0))

    def test_wrong_depth_is_rejected(self):
        self.kwargs["depth_image"] = np.full((80, 100), 2000, dtype=np.uint16)
        result = anchored_depth_observation(**self.kwargs)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "INSUFFICIENT_ANCHOR_DEPTH")

    def test_requires_unique_stable_frames(self):
        config = AnchoredRelockConfig(required_samples=5)
        tracker = MultiFrameAnchoredRelock(config)
        result = anchored_depth_observation(**self.kwargs, config=config)
        self.assertTrue(tracker.observe(1.0, result))
        self.assertFalse(tracker.observe(1.0, result))
        for stamp in (2.0, 3.0, 4.0, 5.0):
            self.assertTrue(tracker.observe(stamp, result))
        self.assertIsNotNone(tracker.result)
        self.assertEqual(tracker.result.sample_count, 5)


if __name__ == "__main__":
    unittest.main()
