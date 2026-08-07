import numpy as np

from core.perception import BoundingBox, CameraIntrinsics, ObjectPoseEstimator


def intrinsics():
    return CameraIntrinsics(100.0, 100.0, 5.0, 5.0, "camera_optical")


def test_invalid_depth_returns_failure():
    estimator = ObjectPoseEstimator()
    depth = np.array(
        [
            [0.0, np.nan, np.inf],
            [-1.0, 0.0, np.nan],
            [np.inf, 0.0, -3.0],
        ]
    )
    result = estimator.estimate(
        BoundingBox(0, 0, 3, 3), depth, intrinsics(), timestamp=1.0
    )
    assert not result.success
    assert result.pose is None
    assert result.reason == "INVALID_DEPTH"


def test_valid_depth_generates_pose():
    estimator = ObjectPoseEstimator()
    depth = np.full((10, 10), 1000, dtype=np.uint16)
    result = estimator.estimate(
        BoundingBox(4, 4, 6, 6),
        depth,
        intrinsics(),
        timestamp=2.0,
        detection_confidence=0.8,
    )
    assert result.success
    assert result.pose.frame_id == "camera_optical"
    assert result.pose.x == 0.0
    assert result.pose.y == 0.0
    assert result.pose.z == 1.0
    assert result.pose.confidence == 0.8
