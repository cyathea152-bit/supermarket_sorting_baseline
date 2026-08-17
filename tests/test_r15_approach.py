import math
import unittest

import numpy as np

from common.r15_approach import (
    ApproachPose,
    BaseSettleTracker,
    LaserSafetyGate,
    ReassociationStatus,
    reassociate_candidates,
    observation_route,
    aisle_aligned_observation_xy,
    select_observation_pose,
)
from common.target_snapshot import planar_pose_transform, transform_point


class ApproachSelectionTests(unittest.TestCase):
    def test_selection_compares_only_odom_coordinates(self):
        poses = (
            ApproachPose("aisle", (1.92, 2.475), 1.0),
            ApproachPose("shelf", (0.852, 2.475), 1.0),
        )
        selected = select_observation_pose((1.14, 3.21, 1.0), poses)
        self.assertEqual(selected.name, "shelf")


class ReassociationTests(unittest.TestCase):
    def setUp(self):
        self.transform = planar_pose_transform(0.8, 2.5, math.pi / 2.0)
        self.overview = transform_point(self.transform, (0.75, -0.1, 0.9))

    def test_unique_candidate_is_selected(self):
        result = reassociate_candidates(
            overview_odom_xyz_m=self.overview,
            t_odom_base_new=self.transform,
            candidate_base_xyz_m=((0.76, -0.11, 0.91), (2.0, 0.0, 0.9)),
            max_distance_m=0.30,
        )
        self.assertEqual(result.status, ReassociationStatus.UNIQUE)
        self.assertEqual(result.selected_index, 0)

    def test_zero_compatible_candidates_is_rejected(self):
        result = reassociate_candidates(
            overview_odom_xyz_m=self.overview,
            t_odom_base_new=self.transform,
            candidate_base_xyz_m=((2.0, 0.0, 0.9),),
            max_distance_m=0.30,
        )
        self.assertEqual(result.status, ReassociationStatus.NONE)
        self.assertIsNone(result.selected_index)

    def test_multiple_compatible_candidates_is_ambiguous(self):
        result = reassociate_candidates(
            overview_odom_xyz_m=self.overview,
            t_odom_base_new=self.transform,
            candidate_base_xyz_m=((0.74, -0.1, 0.9), (0.78, -0.08, 0.9)),
            max_distance_m=0.30,
        )
        self.assertEqual(result.status, ReassociationStatus.AMBIGUOUS)
        self.assertIsNone(result.selected_index)

    def test_nonfinite_candidate_is_not_compatible(self):
        result = reassociate_candidates(
            overview_odom_xyz_m=self.overview,
            t_odom_base_new=self.transform,
            candidate_base_xyz_m=((np.nan, 0.0, 1.0),),
            max_distance_m=0.30,
        )
        self.assertEqual(result.status, ReassociationStatus.NONE)


class BaseSettleTests(unittest.TestCase):
    def test_requires_continuous_settle_window(self):
        tracker = BaseSettleTracker(settle_sec=0.75)
        self.assertFalse(tracker.update(now=1.0, xy_m=(0.0, 0.0), linear_speed_mps=0.0, angular_speed_rps=0.0))
        self.assertFalse(tracker.update(now=1.5, xy_m=(0.001, 0.0), linear_speed_mps=0.0, angular_speed_rps=0.0))
        self.assertTrue(tracker.update(now=1.8, xy_m=(0.001, 0.0), linear_speed_mps=0.0, angular_speed_rps=0.0))

    def test_motion_restarts_settle_window(self):
        tracker = BaseSettleTracker(settle_sec=0.75)
        tracker.update(now=1.0, xy_m=(0.0, 0.0), linear_speed_mps=0.0, angular_speed_rps=0.0)
        self.assertFalse(tracker.update(now=1.5, xy_m=(0.0, 0.0), linear_speed_mps=0.1, angular_speed_rps=0.0))
        self.assertFalse(tracker.update(now=2.0, xy_m=(0.0, 0.0), linear_speed_mps=0.0, angular_speed_rps=0.0))
        self.assertTrue(tracker.update(now=2.8, xy_m=(0.0, 0.0), linear_speed_mps=0.0, angular_speed_rps=0.0))


class MidrangeAndLaserTests(unittest.TestCase):
    def test_midrange_point_uses_target_relative_standoff(self):
        target = np.asarray((1.14, 3.21, 1.27))
        point = aisle_aligned_observation_xy(target)
        self.assertAlmostEqual(point[0], 1.80)
        self.assertAlmostEqual(np.linalg.norm(target[:2] - point), 2.00)
        bearing = math.atan2(target[1] - point[1], target[0] - point[0])
        self.assertTrue(math.isfinite(bearing))

    def test_midrange_point_changes_with_random_target(self):
        first = np.asarray(aisle_aligned_observation_xy((1.14, 3.21, 1.27)))
        second = np.asarray(aisle_aligned_observation_xy((1.34, 3.51, 0.90)))
        self.assertEqual(first[0], second[0])
        self.assertNotEqual(first[1], second[1])

    def test_near_restart_routes_directly_without_aisle_return(self):
        route = observation_route((0.904, 2.295), (1.370, 2.281))
        self.assertEqual(route, ((1.37, 2.281),))

    def test_far_start_keeps_public_aisle_waypoint(self):
        route = observation_route((1.92, -2.65), (1.370, 2.281))
        self.assertEqual(route, ((1.92, 2.281), (1.37, 2.281)))

    def test_laser_gate_fails_closed_on_stale_or_close_scan(self):
        gate = LaserSafetyGate(max_scan_age_s=0.3)
        self.assertEqual(gate.filter(now=1.0, linear=0.2, angular=0.0)[2], "LASER_SCAN_STALE")
        ranges = np.full(360, 2.0)
        ranges[178:181] = 0.3
        gate.update(ranges=ranges, angle_min=-math.pi, angle_increment=2 * math.pi / 360, received_at=1.0)
        self.assertEqual(gate.filter(now=1.1, linear=0.2, angular=0.0), (0.0, 0.0, "LASER_HARD_STOP"))

    def test_laser_gate_slows_then_passes_with_clearance(self):
        gate = LaserSafetyGate()
        ranges = np.full(360, 2.0)
        ranges[170:190] = 0.9
        gate.update(ranges=ranges, angle_min=-math.pi, angle_increment=2 * math.pi / 360, received_at=1.0)
        linear, _, status = gate.filter(now=1.1, linear=0.2, angular=0.0)
        self.assertEqual(status, "LASER_SLOW")
        self.assertGreater(linear, 0.0)
        self.assertLess(linear, 0.2)

    def test_isolated_short_ray_does_not_trigger_emergency(self):
        gate = LaserSafetyGate()
        ranges = np.full(360, 2.0)
        ranges[180] = 0.2
        gate.update(
            ranges=ranges,
            angle_min=-math.pi,
            angle_increment=2 * math.pi / 360,
            received_at=1.0,
        )
        linear, _, status = gate.filter(now=1.1, linear=0.2, angular=0.0)
        self.assertNotEqual(status, "LASER_HARD_STOP")
        self.assertGreater(linear, 0.0)

    def test_invalid_scan_fails_closed(self):
        gate = LaserSafetyGate()
        gate.update(
            ranges=(1.0, 1.0),
            angle_min=0.0,
            angle_increment=0.1,
            received_at=1.0,
        )
        self.assertEqual(
            gate.filter(now=1.1, linear=0.2, angular=0.0),
            (0.0, 0.0, "LASER_SCAN_INVALID"),
        )


if __name__ == "__main__":
    unittest.main()
