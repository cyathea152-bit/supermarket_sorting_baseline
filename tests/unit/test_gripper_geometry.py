import numpy as np
import pytest

from manipulation import (
    GraspEvidence,
    GraspVerification,
    GripperGeometry,
    ObjectDisplacementGuard,
    ObjectDisplacementStatus,
    PreCloseAlignmentCheck,
    PreCloseAlignmentStatus,
    VerificationStatus,
)


@pytest.fixture
def geometry():
    return GripperGeometry.load()


@pytest.fixture
def alignment(geometry):
    return PreCloseAlignmentCheck.load(geometry)


def aligned_case(geometry, alignment):
    object_center = np.asarray([0.82, 0.02, 0.94])
    ee_target = geometry.ee_target_from_grasp_center(object_center)
    return object_center, ee_target, alignment.evaluate(
        object_center=object_center,
        ee_transform=ee_target,
        object_timestamp=10.0,
        evidence_timestamp=10.05,
    )


def test_grasp_center_is_not_assumed_equal_to_ee_origin(geometry):
    assert geometry.ee_to_grasp_center == pytest.approx([0.0, 0.010, -0.023])
    assert not np.allclose(geometry.ee_to_grasp_center, np.zeros(3))


def test_gripper_geometry_transform(geometry):
    desired = np.asarray([0.82, 0.02, 0.94])
    ee_target = geometry.ee_target_from_grasp_center(desired)
    assert geometry.grasp_center_from_ee(ee_target) == pytest.approx(desired)
    assert ee_target[:3, :3] == pytest.approx(geometry.rotation_matrix)


def test_preclose_alignment_accepts_centered_object(geometry, alignment):
    _, _, result = aligned_case(geometry, alignment)
    assert result.status is PreCloseAlignmentStatus.ALIGNED
    assert result.permits_close


def test_preclose_alignment_rejects_lateral_error(geometry, alignment):
    center, ee_target, _ = aligned_case(geometry, alignment)
    shifted = center + ee_target[:3, 1] * 0.025
    result = alignment.evaluate(
        object_center=shifted, ee_transform=ee_target,
        object_timestamp=10.0, evidence_timestamp=10.0,
    )
    assert result.status is PreCloseAlignmentStatus.MISALIGNED
    assert result.lateral_error_m == pytest.approx(0.025)


def test_preclose_alignment_rejects_depth_error(geometry, alignment):
    center, ee_target, _ = aligned_case(geometry, alignment)
    shifted = center + ee_target[:3, 0] * 0.035
    result = alignment.evaluate(
        object_center=shifted, ee_transform=ee_target,
        object_timestamp=10.0, evidence_timestamp=10.0,
    )
    assert result.status is PreCloseAlignmentStatus.MISALIGNED
    assert result.depth_error_m == pytest.approx(0.035)


def test_preclose_alignment_rejects_vertical_error(geometry, alignment):
    center, ee_target, _ = aligned_case(geometry, alignment)
    shifted = center + ee_target[:3, 2] * 0.030
    result = alignment.evaluate(
        object_center=shifted, ee_transform=ee_target,
        object_timestamp=10.0, evidence_timestamp=10.0,
    )
    assert result.status is PreCloseAlignmentStatus.MISALIGNED
    assert result.height_error_m == pytest.approx(0.030)


def test_uncertain_alignment_blocks_close(geometry, alignment):
    result = alignment.evaluate(
        object_center=None, ee_transform=None,
        object_timestamp=None, evidence_timestamp=10.0,
    )
    assert result.status is PreCloseAlignmentStatus.UNCERTAIN
    assert not result.permits_close


def test_object_displacement_during_feed_aborts_close():
    guard = ObjectDisplacementGuard.load()
    guard.arm([0.8, 0.0, 0.94], timestamp=10.0)
    stable = guard.observe([0.81, 0.0, 0.94], timestamp=10.1)
    displaced = guard.observe([0.84, 0.0, 0.94], timestamp=10.2)
    assert stable.status is ObjectDisplacementStatus.STABLE
    assert displaced.status is ObjectDisplacementStatus.DISPLACED
    assert displaced.aborts_close
    assert guard.status(now=10.25).aborts_close


def test_failed_alignment_never_sets_picked(geometry, alignment):
    center, ee_target, _ = aligned_case(geometry, alignment)
    result = alignment.evaluate(
        object_center=center + ee_target[:3, 1] * 0.03,
        ee_transform=ee_target,
        object_timestamp=10.0,
        evidence_timestamp=10.0,
    )
    verification = GraspVerification().evaluate(GraspEvidence(
        close_command_sent=result.permits_close,
        pregrasp_target_confirmed=result.permits_close,
    ))
    assert not result.permits_close
    assert verification.status is not VerificationStatus.CONFIRMED
