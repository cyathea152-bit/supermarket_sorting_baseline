import pytest

from core.perception import BoundingBox, Detection, ObjectPose


def test_detection_format():
    pose = ObjectPose(0.1, 0.2, 1.0, "camera", 3.0, 0.8)
    detection = Detection(
        class_name="kele",
        confidence=0.9,
        bbox=BoundingBox(10, 20, 30, 50),
        timestamp=3.0,
        camera_frame="camera",
        position_3d=pose,
        source="yolo",
    )
    assert detection.bbox.center == (20.0, 35.0)
    assert detection.position_3d is pose


def test_invalid_confidence_rejected():
    with pytest.raises(ValueError, match="confidence"):
        Detection("kele", 1.1, BoundingBox(0, 0, 1, 1), 0.0, "camera")


def test_invalid_bbox_rejected():
    with pytest.raises(ValueError, match="positive width"):
        BoundingBox(5, 5, 5, 10)
