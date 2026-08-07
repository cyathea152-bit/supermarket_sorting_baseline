import cv2
import numpy as np
import pytest

from core.perception import MarkerObservation, ObjectPose
from perception.aruco_backend import ARUCO_DICTIONARY_NAME, MarkerTracker, OpenCVArucoDetector, TimedFrameTransform


def detector_with_camera():
    detector = OpenCVArucoDetector()
    detector.set_camera_info(
        np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]]),
        np.zeros(5), frame_id="camera_optical"
    )
    return detector


def synthetic_marker(marker_id=7):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 180)
    image = np.full((480, 640), 255, dtype=np.uint8)
    image[150:330, 230:410] = marker
    return image


def observation(marker_id, xyz, timestamp):
    return MarkerObservation(marker_id, ObjectPose(*xyz, "world", timestamp, 0.9), timestamp)


def test_opencv_aruco_dictionary():
    detector = detector_with_camera()
    assert ARUCO_DICTIONARY_NAME == "DICT_4X4_50"
    assert detector.dictionary_id == cv2.aruco.DICT_4X4_50
    result = detector.detect(synthetic_marker(7), timestamp=1.0, frame_id="camera_optical")
    assert [item.marker_id for item in result] == [7]
    assert result[0].pose.z > 0.0


def test_marker_pose_requires_camera_info():
    with pytest.raises(RuntimeError, match="CAMERA_INFO_REQUIRED"):
        OpenCVArucoDetector().detect(synthetic_marker(), timestamp=1.0, frame_id="camera_optical")


def test_invalid_marker_pose_rejected():
    with pytest.raises(ValueError, match="homogeneous"):
        TimedFrameTransform(np.zeros((4, 4)), "camera_optical", "world", 1.0)


def test_stale_camera_transform_rejected():
    detector = detector_with_camera()
    detector.set_frame_transform(TimedFrameTransform(np.eye(4), "camera_optical", "world", 1.0))
    with pytest.raises(RuntimeError, match="CAMERA_TF_STALE"):
        detector.detect(synthetic_marker(), timestamp=2.0, frame_id="camera_optical")


def test_marker_multiframe_stability():
    tracker = MarkerTracker(minimum_observations=3, maximum_age_sec=0.5)
    assert not tracker.update([observation(7, (1.0, 2.0, 0.9), 1.0)], now=1.0)[0].stable
    tracker.update([observation(7, (1.002, 2.001, 0.901), 1.1)], now=1.1)
    track = tracker.update([observation(7, (0.999, 2.002, 0.899), 1.2)], now=1.2)[0]
    assert track.stable
    assert track.observation_count == 3


def test_marker_outlier_is_filtered():
    tracker = MarkerTracker(minimum_observations=3)
    samples = [
        observation(7, (1.0, 2.0, 0.9), 1.0),
        observation(7, (1.001, 2.001, 0.901), 1.1),
        observation(7, (0.999, 1.999, 0.899), 1.2),
        observation(7, (9.0, 9.0, 9.0), 1.3),
    ]
    track = tracker.update(samples, now=1.3)[0]
    assert track.stable
    assert track.observation_count == 3
    assert track.pose.x == pytest.approx(1.0, abs=0.002)


def test_stale_marker_not_confirmed():
    tracker = MarkerTracker(maximum_age_sec=0.5)
    tracker.update([observation(7, (1.0, 2.0, 0.9), timestamp) for timestamp in (1.0, 1.1, 1.2)], now=1.2)
    track = tracker.track(7, now=2.0)
    assert not track.stable
    assert track.pose is None
