from core.perception import MarkerObservation, ObjectPose
from semantic_map import PublicSlotProjector


def marker(marker_id, xyz, timestamp=1.0):
    return MarkerObservation(marker_id, ObjectPose(*xyz, "world", timestamp, 0.9), timestamp)


def test_slot_projection_uses_nearest_time_aligned_public_marker():
    target = ObjectPose(0.92, 3.22, 0.94, "world", 1.02, 0.9)
    result = PublicSlotProjector().project(target, (
        marker(29, (1.11, 3.37, 1.11), 1.0),
        marker(28, (0.3, 3.4, 1.1), 1.0),
    ))
    assert result.valid
    assert result.marker.marker_id == 29


def test_slot_projection_rejects_stale_marker():
    target = ObjectPose(0.92, 3.22, 0.94, "world", 2.0, 0.9)
    result = PublicSlotProjector().project(target, (marker(29, (1.11, 3.37, 1.11), 1.0),))
    assert not result.valid
    assert result.reason == "NO_TIME_ALIGNED_PUBLIC_MARKER"


def test_slot_projection_rejects_ambiguous_markers():
    target = ObjectPose(1.0, 3.2, 0.95, "world", 1.0, 0.9)
    result = PublicSlotProjector().project(target, (
        marker(29, (1.1, 3.3, 1.05)),
        marker(28, (0.9, 3.3, 1.05)),
    ))
    assert not result.valid
    assert result.reason == "AMBIGUOUS_NEAREST_MARKER"
