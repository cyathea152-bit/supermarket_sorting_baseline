import math

import numpy as np
import pytest

from core.perception import MarkerObservation, ObjectPose
from manipulation import CarryStatus
from tools.execute_live_kele_grasp import (
    carry_status_to_held_after_lift,
    cartesian_pose_error,
    grasp_posture_converged,
    planned_ee_transform_from_waypoint,
    pregrasp_approval_matches_current,
)
from tools.validate_live_grasp_ik import (
    calibrated_grasp_center,
    make_live_grasp_projector,
)


def transform(*, xyz=(0.0, 0.0, 0.0), yaw=0.0):
    cosine, sine = math.cos(yaw), math.sin(yaw)
    value = np.eye(4)
    value[:3, :3] = np.asarray([
        [cosine, -sine, 0.0],
        [sine, cosine, 0.0],
        [0.0, 0.0, 1.0],
    ])
    value[:3, 3] = xyz
    return value


def test_cartesian_pose_error_reports_translation_and_rotation():
    position_error, orientation_error = cartesian_pose_error(
        transform(), transform(xyz=(0.015, -0.012, 0.010), yaw=0.06)
    )
    assert position_error == np.linalg.norm([0.015, -0.012, 0.010])
    assert orientation_error == pytest.approx(0.06)


def test_cartesian_pose_error_clamps_rotation_cosine():
    target = transform()
    measured = transform()
    measured[0, 0] += 1e-12
    _, orientation_error = cartesian_pose_error(target, measured)
    assert math.isfinite(orientation_error)


@pytest.mark.parametrize(
    ("status", "expected"),
    [
        (CarryStatus.HELD, True),
        (CarryStatus.LOST, False),
        (CarryStatus.UNCERTAIN, None),
    ],
)
def test_carry_status_preserves_three_state_grasp_evidence(status, expected):
    assert carry_status_to_held_after_lift(status) is expected


def test_grasp_posture_requires_spine_and_head_alignment():
    aligned = {
        "slide_joint": 0.11,
        "head_yaw_joint": -0.05,
        "head_pitch_joint": -0.20,
    }
    assert grasp_posture_converged(aligned)
    assert not grasp_posture_converged({**aligned, "slide_joint": 0.07})
    assert not grasp_posture_converged({**aligned, "head_pitch_joint": -0.14})
    assert not grasp_posture_converged({"slide_joint": 0.11})


def test_planned_ee_transform_reconstructs_final_waypoint_pose():
    waypoint = {
        "tool_orientation": transform(yaw=0.4)[:3, :3].tolist(),
        "target_footprint": [0.82, -0.03, 0.94],
    }
    result = planned_ee_transform_from_waypoint(waypoint)
    assert result[:3, :3] == pytest.approx(transform(yaw=0.4)[:3, :3])
    assert result[:3, 3] == pytest.approx([0.82, -0.03, 0.94])
    assert result[3] == pytest.approx([0.0, 0.0, 0.0, 1.0])


@pytest.mark.parametrize(
    "waypoint",
    [
        {"tool_orientation": np.eye(2).tolist(), "target_footprint": [0.8, 0.0, 0.9]},
        {"tool_orientation": np.eye(3).tolist(), "target_footprint": [0.8, math.nan, 0.9]},
        {
            "tool_orientation": np.diag([1.0, 1.0, -1.0]).tolist(),
            "target_footprint": [0.8, 0.0, 0.9],
        },
    ],
)
def test_planned_ee_transform_rejects_invalid_geometry(waypoint):
    with pytest.raises(ValueError):
        planned_ee_transform_from_waypoint(waypoint)


def pregrasp_review(**overrides):
    value = {
        "operator_decision": "APPROVED",
        "alignment_status": "ALIGNED",
        "aruco_id": 28,
        "slot": "D_L1_C2",
        "predicted_grasp_center_footprint": [0.82, -0.02, 0.94],
        "tool_orientation": np.eye(3).tolist(),
        "maximum_object_displacement_m": 0.005,
        "maximum_allowed_displacement_m": 0.025,
    }
    value.update(overrides)
    return value


def test_pregrasp_approval_must_match_current_fresh_geometry():
    approved = pregrasp_review()
    current = pregrasp_review(operator_decision=None)
    assert pregrasp_approval_matches_current(approved, current)


def test_pregrasp_approval_rejects_center_drift_or_displacement():
    approved = pregrasp_review()
    assert not pregrasp_approval_matches_current(
        approved,
        pregrasp_review(
            operator_decision=None,
            predicted_grasp_center_footprint=[0.84, -0.02, 0.94],
        ),
    )
    assert not pregrasp_approval_matches_current(
        approved,
        pregrasp_review(
            operator_decision=None,
            maximum_object_displacement_m=0.026,
        ),
    )


def test_grasp_center_applies_public_visual_calibration():
    raw = np.asarray([0.80, 0.01, 0.94])
    calibrated = calibrated_grasp_center(raw)
    assert calibrated == pytest.approx([0.8265, 0.01, 0.94])
    assert raw == pytest.approx([0.80, 0.01, 0.94])


def test_live_grasp_rejects_lone_adjacent_marker_that_is_too_far():
    projector = make_live_grasp_projector()
    object_pose = ObjectPose(0.0, 0.0, 0.0, "world", 10.0, 0.95)
    adjacent = MarkerObservation(
        29,
        ObjectPose(0.298, 0.0, 0.0, "world", 10.0, 0.95),
        10.0,
    )
    projection = projector.project(object_pose, (adjacent,))
    assert not projection.valid
    assert projection.reason == "OBJECT_OUTSIDE_SLOT_NEIGHBORHOOD"
