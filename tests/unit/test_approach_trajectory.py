from types import SimpleNamespace

import numpy as np
import pytest

from kinematics.approach_trajectory import (
    ApproachTrajectoryPlanner,
    MultiSeedIKSolver,
    deterministic_orientation_candidates,
    deterministic_spine_candidates,
    ee_target_with_orientation,
    orientation_preserves_grasp_geometry,
    trajectory_joint_commands_or_none,
)
from manipulation import GripperGeometry


class FakeKdl:
    def __init__(self, solution_for_x):
        self.spine = SimpleNamespace(joint_limits=[-0.1, 0.5])
        self.right_arm = SimpleNamespace(
            dh=SimpleNamespace(joints_limit=np.asarray([[-1.0, 1.0]] * 6))
        )
        self.solution_for_x = solution_for_x
        self.calls = []
        self.last_target = np.eye(4)

    def inverse_kinematics(self, *, T_left, T_right, ref_pos, target_height):
        self.last_target = np.asarray(T_right, dtype=float)
        self.calls.append(np.asarray(ref_pos, dtype=float).copy())
        value = self.solution_for_x(float(T_right[0, 3]), np.asarray(ref_pos, dtype=float))
        return None if value is None else [np.asarray(value, dtype=float)]

    def forward_kinematics(self, candidate, index):
        return None, self.last_target.copy()


def target(x):
    value = np.eye(4)
    value[0, 3] = x
    return value


def solver(fake, *, maximum_joint_delta_rad=0.65):
    return MultiSeedIKSolver(
        fake,
        maximum_joint_delta_rad=maximum_joint_delta_rad,
    )


def test_all_waypoints_checked_even_after_failure():
    fake = FakeKdl(
        lambda x, seed: None if x == 1.0 else [0.1, 0.0, 0.0, x * 0.1, 0.0, 0.0, 0.0]
    )
    result = solver(fake).solve_trajectory(
        [target(0.0), target(1.0), target(2.0)],
        spine_height=0.1,
        current_joint_state=np.zeros(7),
    )
    assert result["all_waypoints_checked"]
    assert [waypoint["success"] for waypoint in result["waypoints"]] == [True, False, True]


def test_previous_solution_used_as_ik_seed():
    fake = FakeKdl(lambda x, seed: [0.1, x * 0.1, 0.0, 0.0, 0.0, 0.0, 0.0])
    result = solver(fake).solve_trajectory(
        [target(1.0), target(2.0)],
        spine_height=0.1,
        current_joint_state=np.zeros(7),
    )
    second = result["waypoints"][1]
    assert second["attempts"][0]["seed"] == "previous_solution"
    assert second["attempts"][0]["seed_values"] == result["waypoints"][0]["joint_solution"]


def test_multiseed_ik_rejects_joint_limit_solution():
    fake = FakeKdl(lambda x, seed: [0.1, 1.2, 0.0, 0.0, 0.0, 0.0, 0.0])
    result = solver(fake).solve(
        target(0.0),
        spine_height=0.1,
        current_joint_state=np.zeros(7),
    )
    assert not result["success"]
    assert {attempt["reason"] for attempt in result["attempts"]} == {"joint_limit_violation"}


def test_multiseed_ik_rejects_large_joint_jump():
    fake = FakeKdl(lambda x, seed: [0.1, 0.9, 0.0, 0.0, 0.0, 0.0, 0.0])
    result = solver(fake, maximum_joint_delta_rad=0.5).solve(
        target(0.0),
        spine_height=0.1,
        current_joint_state=np.zeros(7),
        previous_solution=np.zeros(7),
    )
    assert not result["success"]
    assert result["reason"] == "joint_jump_exceeded"


def test_trajectory_requires_all_waypoints_reachable():
    fake = FakeKdl(lambda x, seed: None if x == 1.0 else np.zeros(7))
    result = solver(fake).solve_trajectory(
        [target(0.0), target(1.0)],
        spine_height=0.1,
        current_joint_state=np.zeros(7),
    )
    assert not result["admitted"]
    assert result["reason"] == "TRAJECTORY_INCOMPLETE_OR_UNREACHABLE"


def test_spine_candidate_respects_limits():
    candidates = deterministic_spine_candidates(
        0.1,
        (-0.04, 0.87),
        local_half_range_m=2.0,
        step_m=0.1,
        include_full_range=True,
    )
    assert candidates
    assert all(-0.04 <= candidate <= 0.87 for candidate in candidates)
    assert 0.1 in candidates


def test_orientation_candidate_preserves_grasp_geometry():
    geometry = GripperGeometry.load()
    center = np.asarray([0.82, -0.02, 0.94])
    for candidate in deterministic_orientation_candidates(geometry.rotation_matrix):
        assert orientation_preserves_grasp_geometry(
            geometry,
            center,
            candidate["orientation"],
            reference_orientation=geometry.rotation_matrix,
        )


def test_incomplete_trajectory_blocks_arm_motion():
    assert trajectory_joint_commands_or_none({
        "admitted": False,
        "waypoints": [{"success": True, "joint_solution": [0.0] * 7}],
    }) is None


def test_final_grasp_center_not_changed_for_ik_convenience():
    geometry = GripperGeometry.load()
    desired = np.asarray([0.92, -0.04, 0.94])
    for template in ApproachTrajectoryPlanner.trajectory_templates(desired):
        assert np.asarray(template["centers"][-1]) == pytest.approx(desired)
    candidate = deterministic_orientation_candidates(geometry.rotation_matrix)[-1]
    ee = ee_target_with_orientation(geometry, desired, candidate["orientation"])
    assert geometry.grasp_center_from_ee(ee) == pytest.approx(desired)
