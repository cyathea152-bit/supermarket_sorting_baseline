from core.perception import BoundingBox, Detection, MarkerObservation, ObjectPose
from semantic_map import ObjectStatus, SemanticMap


def detection(class_name="kele", x=0.0, timestamp=1.0, confidence=0.9):
    pose = ObjectPose(x, 0.0, 1.0, "map", timestamp, confidence)
    return Detection(
        class_name,
        confidence,
        BoundingBox(0, 0, 10, 10),
        timestamp,
        "camera",
        pose,
        "test",
    )


def test_add_object_instance():
    semantic_map = SemanticMap()
    update = semantic_map.update_detection(detection())
    assert update.success and update.created
    assert update.instance.status is ObjectStatus.VISIBLE
    assert len(semantic_map.instances) == 1


def test_same_class_multiple_instances():
    semantic_map = SemanticMap(association_distance_m=0.25)
    first = semantic_map.update_detection(detection(x=0.0)).instance
    second = semantic_map.update_detection(detection(x=1.0)).instance
    assert first.instance_id != second.instance_id
    assert len(semantic_map.query_object("kele")) == 2


def test_object_update():
    semantic_map = SemanticMap(association_distance_m=0.5)
    first = semantic_map.update_detection(detection(x=0.0)).instance
    update = semantic_map.update_detection(detection(x=0.2, timestamp=2.0, confidence=0.8))
    assert not update.created
    assert update.instance is first
    assert first.pose.x == 0.2
    assert first.last_seen == 2.0


def test_object_loss():
    semantic_map = SemanticMap()
    instance = semantic_map.update_detection(detection(timestamp=1.0)).instance
    changed = semantic_map.mark_lost(now=4.0, timeout_sec=2.0)
    assert changed == (instance,)
    assert instance.status is ObjectStatus.LOST


def test_query_multiple_candidates():
    semantic_map = SemanticMap(association_distance_m=0.2)
    visible = semantic_map.update_detection(detection(x=0.0, confidence=0.8)).instance
    lost = semantic_map.update_detection(detection(x=1.0, confidence=0.9)).instance
    semantic_map.mark_lost(now=5.0, timeout_sec=2.0)
    visible.last_seen = 4.5
    visible.status = ObjectStatus.VISIBLE
    assert semantic_map.query_object("kele") == (visible, lost)
    assert semantic_map.query_object("kele", include_lost=False) == (visible,)


def test_detection_without_pose_is_not_mapped():
    semantic_map = SemanticMap()
    raw = Detection("kele", 0.9, BoundingBox(0, 0, 1, 1), 1.0, "camera")
    update = semantic_map.update_detection(raw)
    assert not update.success
    assert not semantic_map.instances


def test_marker_observation_is_stored_without_product_binding():
    semantic_map = SemanticMap()
    marker = MarkerObservation(
        12, ObjectPose(1.0, 2.0, 0.0, "map", 1.0, 0.8), 1.0
    )
    semantic_map.update_marker(marker)
    assert semantic_map.markers == (marker,)
    assert not semantic_map.instances
