import pytest

from manipulation import (
    DisplacementClassification,
    ObservationQuality,
    SlotRelativeDisplacementEstimator,
)
from perception.p2f_observation import (
    ObservationWindow,
    PublicObservationSample,
    window_noise_statistics,
)


def sample(index=0, *, object_world=(0.5, 0.0, 0.8), marker_world=(0.4, 0.0, 0.9),
           object_camera=None, quality=None, marker_timestamp=None, arm_shift=0.0):
    rgb = 1.0 + index * 0.1
    return PublicObservationSample(
        rgb_timestamp=rgb,
        depth_timestamp=rgb + 0.002,
        joint_timestamp=rgb - 0.003,
        odom_timestamp=rgb + 0.001,
        marker_timestamp=rgb if marker_timestamp is None else marker_timestamp,
        marker_id=28,
        object_camera_pose=object_camera or object_world,
        object_world_pose=object_world,
        marker_camera_pose=marker_world,
        marker_world_pose=marker_world,
        bbox=(340.0, 195.0, 412.0, 345.0),
        confidence=0.94,
        valid_depth_count=4000,
        valid_depth_ratio=0.95,
        depth_median_m=0.72,
        depth_mad_m=0.004,
        depth_percentiles_m=(0.71, 0.72, 0.73),
        odom_pose=(1.1, 2.4, 1.8),
        spine=0.16,
        head_joints=(-0.05, -0.2),
        arm_joints=tuple(arm_shift for _ in range(6)),
        quality=quality or ObservationQuality(timestamp_alignment=0.005),
    )


def observations(**kwargs):
    return [sample(index, **kwargs).as_slot_observation() for index in range(3)]


def test_real_timestamps_are_not_copied_from_detection():
    value = sample()
    assert value.rgb_timestamp != value.depth_timestamp
    assert value.rgb_timestamp != value.joint_timestamp
    assert value.maximum_time_skew_sec == pytest.approx(0.005)


def test_marker_pose_is_refreshed_each_sample():
    fresh = ObservationWindow(minimum_samples=2)
    fresh.add(sample(0))
    fresh.add(sample(1))
    assert fresh.marker_refreshed_each_sample
    stale = ObservationWindow(minimum_samples=2)
    stale.add(sample(0, marker_timestamp=1.0))
    stale.add(sample(1, marker_timestamp=1.0))
    assert not stale.marker_refreshed_each_sample


def test_baseline_window_requires_multiple_samples():
    window = ObservationWindow(minimum_samples=3)
    window.add(sample(0))
    window.add(sample(1))
    assert not window.ready
    with pytest.raises(ValueError, match="BASELINE_WINDOW"):
        window.require_ready()


def test_static_slot_relative_noise_is_measured():
    values = [
        sample(0),
        sample(1, object_world=(0.501, 0.0, 0.8)),
        sample(2, object_world=(0.499, 0.0, 0.8)),
    ]
    stats = window_noise_statistics(values)["slot_relative"]
    assert stats.count == 3
    assert stats.range[0] == pytest.approx(0.002)
    assert stats.std[0] > 0.0


def test_common_world_motion_returns_no_displacement():
    before = observations()
    after = observations(object_world=(0.55, 0.0, 0.8), marker_world=(0.45, 0.0, 0.9))
    result = SlotRelativeDisplacementEstimator().evaluate(before, after)
    assert result.classification is DisplacementClassification.NO_DISPLACEMENT


def test_camera_pose_jump_is_observation_uncertain():
    result = SlotRelativeDisplacementEstimator().evaluate(
        observations(), observations(object_camera=(0.56, 0.0, 0.8))
    )
    assert result.classification is DisplacementClassification.OBSERVATION_UNCERTAIN
    assert result.reason == "CAMERA_FRAME_POSE_JUMP"


def test_depth_quality_drop_blocks_displacement_decision():
    low_depth = ObservationQuality(valid_depth_ratio=0.10, timestamp_alignment=0.005)
    result = SlotRelativeDisplacementEstimator().evaluate(
        observations(), observations(object_world=(0.54, 0.0, 0.8), quality=low_depth)
    )
    assert result.classification is DisplacementClassification.OBSERVATION_UNCERTAIN


def test_safe_arm_motion_does_not_imply_object_motion():
    before = [sample(index, arm_shift=0.0).as_slot_observation() for index in range(3)]
    after = [sample(index, arm_shift=0.5).as_slot_observation() for index in range(3)]
    result = SlotRelativeDisplacementEstimator().evaluate(before, after)
    assert result.classification is DisplacementClassification.NO_DISPLACEMENT
