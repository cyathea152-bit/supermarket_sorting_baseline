import pytest

from core.perception import MarkerObservation, ObjectPose


def test_marker_observation_format():
    pose = ObjectPose(1.0, 2.0, 3.0, "map", 4.0, 0.9)
    observation = MarkerObservation(marker_id=7, pose=pose, timestamp=4.0)
    assert observation.marker_id == 7
    assert observation.pose is pose


def test_marker_id_is_not_a_product_binding():
    observation = MarkerObservation(
        marker_id=32,
        pose=ObjectPose(0.0, 0.0, 1.0, "camera", 1.0, 0.7),
        timestamp=1.0,
    )
    assert not hasattr(observation, "product_kind")


def test_invalid_marker_id_rejected():
    with pytest.raises(ValueError, match="marker_id"):
        MarkerObservation(
            marker_id=-1,
            pose=ObjectPose(0.0, 0.0, 1.0, "camera", 1.0, 0.7),
            timestamp=1.0,
        )
