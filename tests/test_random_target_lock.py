import unittest

import numpy as np

from perception.random_target_lock import (
    LockConfig,
    MultiFrameTargetLock,
    SearchState,
    SearchTimeoutTracker,
    TargetObservation,
)


def observation(
    stamp,
    kind="kele",
    base=(0.80, 0.02, 0.90),
    camera=(0.01, -0.02, 1.10),
    confidence=0.8,
    depth_ratio=0.75,
    depth_stamp=None,
    joint_stamp=None,
):
    return TargetObservation(
        kind=kind,
        confidence=confidence,
        bbox_xyxy=(10.0, 20.0, 40.0, 80.0),
        rgb_stamp=float(stamp),
        depth_stamp=float(stamp if depth_stamp is None else depth_stamp),
        joint_stamp=float(stamp if joint_stamp is None else joint_stamp),
        camera_xyz=tuple(camera),
        base_xyz=tuple(base),
        depth_valid_ratio=depth_ratio,
    )


class MultiFrameTargetLockTests(unittest.TestCase):
    def setUp(self):
        self.lock = MultiFrameTargetLock(
            LockConfig(required_samples=5, history_size=8, max_jump_m=0.15)
        )
        self.lock.set_target("kele")

    def test_state_chain_stops_at_target_locked(self):
        self.assertEqual(self.lock.state, SearchState.SEARCH_TARGET)
        for index in range(5):
            accepted = self.lock.observe(
                observation(index + 1, base=(0.80 + index * 0.002, 0.02, 0.90))
            )
            self.assertTrue(accepted)
            if index == 0:
                self.assertEqual(self.lock.state, SearchState.TARGET_CANDIDATE)
            elif index < 4:
                self.assertEqual(self.lock.state, SearchState.TARGET_3D_VALIDATE)
        self.assertEqual(self.lock.state, SearchState.TARGET_LOCKED)
        self.assertEqual(self.lock.result.sample_count, 5)
        self.assertFalse(self.lock.observe(observation(6)))

    def test_other_class_never_falls_back(self):
        selected = self.lock.choose_observation(
            [observation(1, kind="pingguo", confidence=0.99)]
        )
        self.assertIsNone(selected)
        self.assertEqual(self.lock.state, SearchState.SEARCH_TARGET)

    def test_invalid_and_unsynchronized_3d_are_rejected(self):
        invalid = (
            observation(1, camera=(0.0, 0.0, 0.0)),
            observation(2, base=(np.nan, 0.0, 1.0)),
            observation(3, depth_ratio=0.0),
            observation(4, depth_stamp=3.0),
            observation(5, joint_stamp=4.0),
        )
        for item in invalid:
            with self.subTest(item=item):
                self.assertFalse(self.lock.observe(item))
        self.assertEqual(self.lock.samples, ())
        self.assertIsNone(self.lock.result)

    def test_obvious_position_jump_is_not_counted(self):
        self.assertTrue(self.lock.observe(observation(1)))
        self.assertFalse(self.lock.observe(observation(2, base=(1.20, 0.02, 0.90))))
        self.assertEqual(len(self.lock.samples), 1)
        self.assertNotEqual(self.lock.state, SearchState.TARGET_LOCKED)

    def test_lock_reports_robust_coordinates_and_statistics(self):
        bases = [
            (0.80, 0.02, 0.90),
            (0.81, 0.01, 0.91),
            (0.79, 0.03, 0.89),
            (0.805, 0.02, 0.90),
            (0.795, 0.02, 0.90),
        ]
        for index, base in enumerate(bases, start=1):
            self.lock.observe(observation(index, base=base))
        result = self.lock.result
        np.testing.assert_allclose(result.base_xyz_m, (0.80, 0.02, 0.90))
        self.assertLess(result.max_jump_m, 0.04)
        self.assertTrue(np.all(np.asarray(result.position_std_m) < 0.02))
        self.assertAlmostEqual(result.depth_valid_ratio, 0.75)
        self.assertEqual(result.bbox_xyxy, (10.0, 20.0, 40.0, 80.0))
        self.assertEqual(result.rgb_stamp, 5.0)
        self.assertEqual(result.depth_stamp, 5.0)
        self.assertEqual(result.joint_stamp, 5.0)

    def test_same_rgb_frame_is_counted_only_once(self):
        self.assertTrue(self.lock.observe(observation(1)))
        self.assertFalse(self.lock.observe(observation(1, base=(0.81, 0.02, 0.90))))
        self.assertEqual(len(self.lock.samples), 1)


class SearchTimeoutTrackerTests(unittest.TestCase):
    def test_no_target_timeout_continues_to_next_observation(self):
        search = SearchTimeoutTracker(2, dwell_s=1.0, timeout_s=4.0)
        search.mark_parked(10.0)
        self.assertFalse(search.ready(10.9))
        self.assertTrue(search.ready(11.0))
        self.assertFalse(search.advance_if_timed_out(20.0))
        search.note_vision_frame(11.0)
        self.assertFalse(search.advance_if_timed_out(14.9))
        self.assertTrue(search.advance_if_timed_out(15.0))
        self.assertEqual(search.index, 1)
        self.assertIsNone(search.parked_at)


if __name__ == "__main__":
    unittest.main()
