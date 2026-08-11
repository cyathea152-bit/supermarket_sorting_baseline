import pytest

from manipulation import (
    DisplacementClassification,
    GraspDetectionEvidence,
    GraspEvidenceRecorder,
    GraspEvidenceSample,
    EvidenceManipulationState,
    ObservationQuality,
    SlotRelativeDisplacementEstimator,
    SlotRelativeObservation,
)


def observation(index, *, object_world=(0.5, 0.0, 0.8), marker_world=(0.4, 0.0, 0.9), quality=None):
    timestamp = 1.0 + index * 0.01
    return SlotRelativeObservation(
        timestamp,
        object_world,
        marker_world,
        quality or ObservationQuality(),
        object_camera_pose=object_world,
        marker_camera_pose=marker_world,
        depth_timestamp=timestamp,
        joint_timestamp=timestamp,
        odom_timestamp=timestamp,
        marker_timestamp=timestamp,
    )


def window(*, object_world=(0.5, 0.0, 0.8), marker_world=(0.4, 0.0, 0.9), quality=None):
    return [observation(index, object_world=object_world, marker_world=marker_world, quality=quality) for index in range(3)]


def test_slot_relative_pose_is_invariant_to_world_transform_shift():
    original = observation(0)
    shifted = observation(1, object_world=(1.5, -2.0, 1.1), marker_world=(1.4, -2.0, 1.2))
    assert shifted.slot_relative_pose == pytest.approx(original.slot_relative_pose)


def test_marker_and_object_common_shift_not_object_displacement():
    result = SlotRelativeDisplacementEstimator().evaluate(
        window(), window(object_world=(0.55, 0.0, 0.8), marker_world=(0.45, 0.0, 0.9))
    )
    assert result.classification is DisplacementClassification.NO_DISPLACEMENT
    assert result.reason == "OBJECT_AND_MARKER_COMMON_WORLD_SHIFT"


def test_object_relative_marker_motion_detects_real_displacement():
    result = SlotRelativeDisplacementEstimator().evaluate(
        window(), window(object_world=(0.54, 0.0, 0.8))
    )
    assert result.classification is DisplacementClassification.CONFIRMED_DISPLACEMENT


def test_single_outlier_does_not_confirm_displacement():
    post = window()
    post[-1] = observation(2, object_world=(0.60, 0.0, 0.8))
    result = SlotRelativeDisplacementEstimator().evaluate(window(), post)
    assert result.classification is DisplacementClassification.NO_DISPLACEMENT


def test_low_depth_quality_returns_uncertain():
    low_depth = ObservationQuality(valid_depth_ratio=0.1)
    result = SlotRelativeDisplacementEstimator().evaluate(window(), window(quality=low_depth))
    assert result.classification is DisplacementClassification.OBSERVATION_UNCERTAIN

def test_occluded_detection_returns_uncertain():
    occluded = ObservationQuality(occlusion_indicator=True)
    result = SlotRelativeDisplacementEstimator().evaluate(window(), window(quality=occluded))
    assert result.classification is DisplacementClassification.OBSERVATION_UNCERTAIN


def test_stale_joint_state_cannot_transform_object():
    stale = ObservationQuality(timestamp_alignment=0.20)
    assert not stale.valid
    result = SlotRelativeDisplacementEstimator().evaluate(window(quality=stale), window())
    assert result.classification is DisplacementClassification.OBSERVATION_UNCERTAIN


def test_image_joint_timestamp_mismatch_rejected():
    recorder = GraspEvidenceRecorder(maximum_timestamp_skew_sec=0.05)
    with pytest.raises(ValueError, match="TIME_MISALIGNED"):
        recorder.record(GraspEvidenceSample(
            timestamp=1.0,
            camera_timestamp=1.0,
            object_timestamp=1.0,
            ee_timestamp=1.0,
            detection=GraspDetectionEvidence("kele", 0.9, (1.0, 1.0, 2.0, 2.0)),
            object_world_pose=(0.5, 0.0, 0.8),
            ee_world_pose=(0.4, 0.0, 0.8),
            gripper_position=0.5,
            aruco_id=28,
            slot_world_pose=(0.4, 0.0, 0.9),
            robot_odom=(0.0, 0.0, 0.0),
            manipulation_state=EvidenceManipulationState.BASELINE_EVIDENCE,
            joint_timestamp=0.8,
        ))


def test_multiple_stable_samples_required_for_displacement():
    result = SlotRelativeDisplacementEstimator().evaluate(
        window()[:2], window(object_world=(0.54, 0.0, 0.8))
    )
    assert result.classification is DisplacementClassification.OBSERVATION_UNCERTAIN


def test_world_and_slot_relative_conflict_returns_uncertain():
    # Object and marker move in opposite directions so the relative evidence
    # exceeds the physical threshold while the object remains world-stable.
    result = SlotRelativeDisplacementEstimator().evaluate(
        window(), window(object_world=(0.5, 0.0, 0.8), marker_world=(0.36, 0.0, 0.9))
    )
    assert result.classification is DisplacementClassification.OBSERVATION_UNCERTAIN
