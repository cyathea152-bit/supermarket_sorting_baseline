import pytest

from core.perception import ObjectPose
from semantic_map import (
    ObjectStatus,
    ShelfSlot,
    SlotAssociation,
    SlotAssociationStatus,
    aruco_id_to_slot,
    slot_to_aruco_id,
)


def pose(x=1.0, y=2.0, z=0.9, timestamp=1.0, confidence=0.9, frame="world"):
    return ObjectPose(x, y, z, frame, timestamp, confidence)


def test_aruco_slot_mapping_all_45():
    seen = set()
    for aruco_id in range(45):
        slot = aruco_id_to_slot(aruco_id)
        assert slot.aruco_id == aruco_id
        assert slot_to_aruco_id(slot.shelf, slot.layer, slot.column) == aruco_id
        seen.add(slot.slot_key)
    assert len(seen) == 45


def test_aruco_slot_reverse_mapping():
    assert slot_to_aruco_id("A", 1, 1) == 0
    assert slot_to_aruco_id("B", 3, 3) == 17
    assert slot_to_aruco_id("D", 2, 3) == 32
    assert slot_to_aruco_id("E", 3, 3) == 44


def test_aruco_does_not_imply_product_kind():
    slot = aruco_id_to_slot(32)
    assert not hasattr(slot, "kind")
    assert not hasattr(slot, "product_kind")


def test_object_can_associate_with_slot():
    from semantic_map import ObjectInstance

    instance = ObjectInstance("kele-1", "kele", pose(), 0.9, 1.0)
    slot = aruco_id_to_slot(4)
    association = SlotAssociation(min_frames=3)
    for timestamp in (1.0, 1.1, 1.2):
        result = association.associate_instance(instance, slot, timestamp=timestamp)
    assert result.graspable
    assert instance.status is ObjectStatus.GRASPABLE
    assert instance.aruco_id == 4
    assert association.can_grasp(instance, now=1.2)


def test_wrong_slot_rejected():
    from semantic_map import ObjectInstance

    instance = ObjectInstance("kele-1", "kele", pose(), 0.9, 1.0)
    association = SlotAssociation(min_frames=1)
    first = aruco_id_to_slot(0)
    second = aruco_id_to_slot(1)
    association.associate_instance(instance, first, timestamp=1.0)
    result = association.associate_instance(instance, second, timestamp=1.1)
    assert not result.success
    assert result.status is SlotAssociationStatus.REJECTED


def test_low_confidence_slot_not_graspable():
    slot = aruco_id_to_slot(0)
    association = SlotAssociation(min_frames=2, min_confidence=0.8)
    for timestamp in (1.0, 1.1):
        result = association.observe(slot, "kele", pose(timestamp=timestamp, confidence=0.4), confidence=0.4)
    assert result.status is SlotAssociationStatus.SLOT_CONFIRMED
    assert not result.graspable


def test_xyz_is_separate_per_kind():
    slot = aruco_id_to_slot(0)
    association = SlotAssociation(min_frames=2)
    association.observe(slot, "kele", pose(x=1.0), timestamp=1.0)
    association.observe(slot, "kele", pose(x=1.01, timestamp=1.1), timestamp=1.1)
    association.observe(slot, "zhijin", pose(x=2.0, timestamp=1.0), timestamp=1.0)
    association.observe(slot, "zhijin", pose(x=2.01, timestamp=1.1), timestamp=1.1)
    assert association.latest(slot.slot_key, "kele", now=1.1).pose.x < 1.1
    assert association.latest(slot.slot_key, "zhijin", now=1.1).pose.x > 1.9


def test_other_kind_xyz_does_not_replace_target():
    slot = aruco_id_to_slot(0)
    association = SlotAssociation(min_frames=1)
    association.observe(slot, "kele", pose(x=1.0), timestamp=1.0)
    association.observe(slot, "zhijin", pose(x=3.0), timestamp=1.0)
    assert association.latest(slot.slot_key, "kele", now=1.0).pose.x == pytest.approx(1.0)


def test_xyz_outlier_is_rejected():
    slot = aruco_id_to_slot(0)
    association = SlotAssociation(min_frames=3)
    for timestamp, x in ((1.0, 1.0), (1.1, 1.01), (1.2, 1.0), (1.3, 4.0)):
        result = association.observe(slot, "kele", pose(x=x, timestamp=timestamp), timestamp=timestamp)
    assert result.graspable
    assert result.pose.x == pytest.approx(1.0, abs=0.03)
    assert result.sample_count == 3


def test_stale_xyz_cannot_grasp():
    from semantic_map import ObjectInstance

    slot = aruco_id_to_slot(0)
    instance = ObjectInstance("kele-1", "kele", pose(timestamp=1.0), 0.9, 1.0)
    association = SlotAssociation(min_frames=1, max_sample_age_sec=0.5)
    association.associate_instance(instance, slot, timestamp=1.0)
    assert not association.can_grasp(instance, now=2.0)
