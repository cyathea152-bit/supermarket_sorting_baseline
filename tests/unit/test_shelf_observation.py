from pathlib import Path

from semantic_map import (
    ArucoCoverageMatrix,
    HeadScanSafetyGate,
    MarkerCoverageObservation,
    ObservationWorldPose,
    ShelfObservationPose,
)


def observation_pose(**changes):
    values = {
        "name": "shelf_d_public_1",
        "world_pose": ObservationWorldPose(1.26, 2.09, 1.57),
        "shelf": "D",
        "allowed_head_pan_range": (-0.2, 0.2),
        "allowed_head_tilt_range": (-0.1, 0.2),
        "minimum_clearance": 0.77,
        "visible_marker_ids_observed": (29, 32, 37),
        "source": "PUBLIC_SENSOR_CALIBRATION",
        "calibrated_at": "2026-08-10T02:00:00Z",
        "confidence": 0.9,
    }
    values.update(changes)
    return ShelfObservationPose(**values)


def test_observation_pose_has_provenance():
    assert observation_pose().source == "PUBLIC_SENSOR_CALIBRATION"
    try:
        observation_pose(source="SERVER_GROUND_TRUTH")
    except ValueError as exc:
        assert "public provenance" in str(exc)
    else:
        raise AssertionError("non-public shelf pose provenance was accepted")


def test_head_scan_requires_base_stop():
    gate = HeadScanSafetyGate()
    stopped = dict(desired_linear=0.0, desired_angular=0.0, actual_linear=0.0,
                   actual_angular=0.0, odom_linear=0.0, odom_angular=0.0)
    assert gate.permits(**stopped)
    assert not gate.permits(**{**stopped, "desired_linear": 0.02})
    assert not gate.permits(**{**stopped, "actual_angular": 0.02})
    assert not gate.permits(**{**stopped, "odom_linear": 0.02})


def test_marker_coverage_never_fabricates_missing_ids(tmp_path: Path):
    matrix = ArucoCoverageMatrix(minimum_stable_frames=1)
    matrix.record(MarkerCoverageObservation(
        29, "shelf_d_public_1", "camera", True, 13.1, 1e-6, 1.31, 0.0, 0.0,
        "marker_29.png",
    ))
    matrix.set_failure_reason(30, "OCCLUDED")
    rows = matrix.rows()
    assert len(rows) == 45
    assert matrix.observed_ids() == (29,)
    assert matrix.validated_ids() == (29,)
    assert rows[30]["failure_reason"] == "OCCLUDED"
    assert not rows[30]["observed"]
    matrix.write_csv(tmp_path / "coverage.csv")
    merged = ArucoCoverageMatrix(minimum_stable_frames=1)
    merged.merge_csv(tmp_path / "coverage.csv", fallback_observation_pose="fallback")
    assert merged.observed_ids() == (29,)
    assert not merged.rows()[30]["observed"]


def test_search_pose_contains_no_product_coordinate():
    payload = observation_pose().as_dict()
    serialized = repr(payload).lower()
    assert "product" not in serialized
    assert "target_kind" not in serialized
    assert set(payload["world_pose"]) == {"x", "y", "yaw", "frame_id"}
