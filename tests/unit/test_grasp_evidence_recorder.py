import pytest

from manipulation import (
    CarryDecisionGate,
    CarryStatus,
    EvidenceManipulationState,
    GraspDetectionEvidence,
    GraspEvidence,
    GraspEvidenceRecorder,
    GraspEvidenceSample,
    GraspVerification,
    ObjectFollowAnalyzer,
    OcclusionDecision,
    OcclusionEvidencePolicy,
    VerificationStatus,
    VisualPoseSample,
)


def sample(timestamp=1.0, *, object_timestamp=None, object_pose=(0.52, 0.0, 0.82), state=EvidenceManipulationState.LIFT):
    detection = None if object_pose is None else GraspDetectionEvidence("kele", 0.9, (10.0, 20.0, 30.0, 40.0))
    return GraspEvidenceSample(
        timestamp=timestamp,
        camera_timestamp=timestamp,
        object_timestamp=timestamp if object_timestamp is None and object_pose is not None else object_timestamp,
        ee_timestamp=timestamp + 0.01,
        detection=detection,
        object_world_pose=object_pose,
        ee_world_pose=(0.5, 0.0, 0.8),
        gripper_position=0.2,
        aruco_id=29,
        slot_world_pose=(1.1, 3.4, 1.1),
        robot_odom=(1.2, 2.0, 1.9),
        manipulation_state=state,
    )


def test_grasp_samples_are_time_aligned():
    recorder = GraspEvidenceRecorder(maximum_timestamp_skew_sec=0.05)
    recorder.record(sample())
    with pytest.raises(ValueError, match="TIME_MISALIGNED"):
        recorder.record(sample(2.0, object_timestamp=1.8))


def test_object_follow_requires_object_motion():
    values = [VisualPoseSample(1.0 + index * 0.1, (0.5, 0.0, 0.8), (0.5, 0.0, 0.8 + index * 0.02)) for index in range(5)]
    assert not ObjectFollowAnalyzer().evaluate(values).confirmed


def test_object_follow_requires_ee_motion():
    values = [VisualPoseSample(1.0 + index * 0.1, (0.5, 0.0, 0.8 + index * 0.02), (0.5, 0.0, 0.8)) for index in range(5)]
    result = ObjectFollowAnalyzer().evaluate(values)
    assert not result.confirmed
    assert result.reason == "EE_MOTION_TOO_SMALL"


def test_object_follow_requires_relative_stability():
    values = [VisualPoseSample(1.0 + index * 0.1, (0.5 + index * 0.04, 0.0, 0.8 + index * 0.02), (0.5, 0.0, 0.8 + index * 0.02)) for index in range(5)]
    result = ObjectFollowAnalyzer().evaluate(values)
    assert not result.confirmed
    assert result.relative_pose_std > 0.0


def test_occlusion_does_not_auto_confirm():
    decision = OcclusionEvidencePolicy().evaluate(
        object_visible=False,
        recent_detection_fresh=False,
        depth_changed_near_gripper=False,
        near_gripper_features=False,
    )
    assert decision is OcclusionDecision.UNCERTAIN


def test_target_still_in_slot_is_failed():
    result = GraspVerification().evaluate(
        GraspEvidence(close_command_sent=True, object_remaining_in_slot=True)
    )
    assert result.status is VerificationStatus.FAILED


def test_carry_uncertain_blocks_navigation():
    assert not CarryDecisionGate.permits_navigation(CarryStatus.UNCERTAIN)


def test_carry_lost_blocks_delivery():
    assert not CarryDecisionGate.permits_delivery(CarryStatus.LOST)
