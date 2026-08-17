import pytest
import numpy as np

from perception.kele_detect import KeleDetectNode
from perception.timing import nearest_timed_sample, public_state_is_fresh


def test_public_perception_state_must_be_time_aligned():
    assert public_state_is_fresh(1.10, (1.0, 1.05, 0.95), 0.20)
    assert not public_state_is_fresh(1.10, (0.80, 1.05, 0.95), 0.20)


def test_nearest_public_state_uses_capture_time_not_callback_time():
    assert nearest_timed_sample(1.1, ((1.0, "old"), (1.09, "capture"), (1.4, "latest"))) == (1.09, "capture")


def test_nearest_public_state_rejects_invalid_timestamps():
    with pytest.raises(ValueError, match="finite"):
        nearest_timed_sample(1.0, ((float("nan"), "invalid"),))


def test_bbox_depth_uses_robust_inner_object_region():
    depth = np.full((80, 80), 1400, dtype=np.uint16)
    depth[20:60, 30:50] = 900
    depth[36:45, 36:45] = 1400
    assert KeleDetectNode.bbox_depth_m(depth, 40, 40, 20, 40) == pytest.approx(0.9)
