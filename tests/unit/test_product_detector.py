from pathlib import Path

import pytest

from core.perception import (
    ProductDetector,
    ProductSupport,
    detections_from_records,
    inspect_public_models,
)


def test_detector_support_matrix():
    matrix = inspect_public_models(
        ("kele", "sanmingzhi", "heweidao"),
        weights_dir=Path("weights"),
    )
    assert matrix.get("kele").perception_available
    assert not matrix.get("sanmingzhi").perception_available
    assert matrix.available_kinds == frozenset({"kele"})


def test_missing_model_not_reported_as_supported():
    matrix = inspect_public_models(("pingguo",), weights_dir=Path("/tmp/no_m4_models"))
    entry = matrix.get("pingguo")
    assert not entry.perception_available
    assert not entry.perception_validated
    with pytest.raises(ValueError):
        matrix.mark_validated("pingguo")


def test_product_detector_is_abstract_and_records_normalize():
    assert ProductDetector.__abstractmethods__
    detections = detections_from_records(
        ({"class": "kele", "conf": 0.9, "x": 10, "y": 20, "w": 4, "h": 8},),
        timestamp=1.0,
        camera_frame="camera",
    )
    assert len(detections) == 1
    assert detections[0].bbox.center == (12.0, 24.0)
    assert detections[0].source == "detector"
