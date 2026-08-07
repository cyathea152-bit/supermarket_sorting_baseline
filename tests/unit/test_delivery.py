import inspect

import pytest

from core.perception import ObjectPose
from delivery import (
    DeliveryController,
    DeliveryEvidence,
    DeliveryPlatformModel,
    DeliveryReservationManager,
    DeliverySlotStatus,
    DeliveryVerification,
    DeliveryVerificationStatus,
    DeliveryPlatformCalibrator,
    DeliveryPlatformPose,
    DeliveryPose,
    PlatformAnchorProvenance,
    PlatformDimensions,
    PlatformObservation,
)
from navigation import generate_delivery_goal
from semantic_map import ObjectInstance, ObjectStatus


def item(instance_id="kele-1", status=ObjectStatus.GRASPABLE):
    return ObjectInstance(
        instance_id,
        "kele",
        ObjectPose(1.0, 2.0, 0.9, "world", 1.0, 0.9),
        0.9,
        1.0,
        status,
    )


def platform():
    return DeliveryPlatformModel.load()


def test_five_delivery_slots_are_distinct():
    model = platform()
    assert len(model.slots) >= 5
    assert len({slot.slot_id for slot in model.slots}) >= 5
    assert len({(slot.pose.x, slot.pose.y, slot.pose.z) for slot in model.slots}) >= 5


def test_delivery_slot_can_be_reserved():
    manager = DeliveryReservationManager(platform())
    reservation = manager.reserve(item(), target_id="target-1", grasp_family="cylindrical_bottle")
    assert reservation.slot_id == "slot_1"
    assert manager.platform.get("slot_1").status is DeliverySlotStatus.RESERVED


def test_reserved_slot_not_given_to_second_target():
    manager = DeliveryReservationManager(platform())
    first = manager.reserve(item("kele-1"), target_id="target-1", grasp_family="cylindrical_bottle")
    second = manager.reserve(item("kele-2"), target_id="target-2", grasp_family="cylindrical_bottle")
    assert second.slot_id != first.slot_id


def test_failed_pick_releases_delivery_slot():
    manager = DeliveryReservationManager(platform())
    first_item = item()
    reservation = manager.reserve(first_item, target_id="target-1", grasp_family="cylindrical_bottle")
    assert manager.release_for_instance(first_item)
    assert manager.platform.get(reservation.slot_id).status is DeliverySlotStatus.FREE
    assert first_item.reservation_id is None


def test_occupied_slot_not_reused():
    manager = DeliveryReservationManager(platform())
    first_item = item()
    first = manager.reserve(first_item, target_id="target-1", grasp_family="cylindrical_bottle")
    manager.mark_occupied(first.reservation_id)
    second = manager.reserve(item("kele-2"), target_id="target-2", grasp_family="cylindrical_bottle")
    assert second.slot_id != first.slot_id
    assert manager.platform.get(first.slot_id).status is DeliverySlotStatus.OCCUPIED


def test_existing_same_kind_does_not_confirm_delivery():
    result = DeliveryVerification().evaluate(
        DeliveryEvidence(
            "kele-new", "slot_1", True, True, True, None, None,
            observed_instance_id="kele-old", same_kind_visible=True,
        )
    )
    assert result.status is DeliveryVerificationStatus.UNCERTAIN


def test_release_alone_does_not_confirm_delivery():
    result = DeliveryVerification().evaluate(
        DeliveryEvidence("kele-new", "slot_1", True, True, True, None, True)
    )
    assert result.status is DeliveryVerificationStatus.UNCERTAIN


def test_new_slot_occupancy_can_confirm_delivery():
    result = DeliveryVerification().evaluate(
        DeliveryEvidence(
            "kele-new", "slot_1", True, True, True, True, True,
            observed_instance_id="kele-new",
            gripper_open_after=True,
            arm_retreated=True,
            observed_slot_id="slot_1",
            platform_pose_matches=True,
        )
    )
    assert result.status is DeliveryVerificationStatus.CONFIRMED


def test_uncertain_delivery_not_done():
    model = platform()
    manager = DeliveryReservationManager(model)
    instance = item(status=ObjectStatus.PICKED)
    reservation = manager.reserve(instance, target_id="target-1", grasp_family="cylindrical_bottle")
    instance.status = ObjectStatus.PICKED
    controller = DeliveryController()
    controller.start(instance, model.get(reservation.slot_id))
    result = controller.verify(
        DeliveryEvidence(instance.instance_id, reservation.slot_id, True, True, True, None, None)
    )
    assert result.status is DeliveryVerificationStatus.UNCERTAIN
    assert controller.phase.value == "UNCERTAIN"


def test_delivery_never_publishes_cmd_vel():
    import delivery.controller as module

    source = inspect.getsource(module)
    assert "create_publisher" not in source
    assert '"/cmd_vel"' not in source


def test_missing_platform_pose_is_explicit():
    result = generate_delivery_goal(platform(), instance_id="kele-1", delivery_slot_id="slot_1")
    assert not result.success
    assert result.reason == "DELIVERY_PLATFORM_POSE_UNKNOWN"


def test_delivery_pose_has_provenance():
    provenance = PlatformAnchorProvenance(
        "PUBLIC_SENSOR_CALIBRATION", "m45 calibration capture", "run 1",
        "RGB-D ROI plane and odom/FK",
    )
    anchor = DeliveryPlatformPose(
        DeliveryPose(1.0, 2.0, 0.7, 0.0, 0.0, 0.2, "world"),
        provenance.pose_source, 1.0, 0.9,
        provenance.source_document, provenance.source_section,
    )
    assert anchor.source_document == "m45 calibration capture"


def test_delivery_slots_generated_from_platform_pose():
    slots = DeliveryPlatformCalibrator.generate_slots(
        PlatformDimensions(0.8, 0.5, 0.08, 0.05),
        allowed_family=("cylindrical_bottle",),
    )
    assert len(slots) == 5
    assert len({(slot.pose.x, slot.pose.y) for slot in slots}) == 5


def test_delivery_slots_inside_platform_bounds():
    dimensions = PlatformDimensions(0.8, 0.5, 0.08, 0.05)
    slots = DeliveryPlatformCalibrator.generate_slots(
        dimensions, allowed_family=("cylindrical_bottle",),
    )
    DeliveryPlatformCalibrator.validate_slots(slots, dimensions)
    assert all(abs(slot.pose.x) <= dimensions.width / 2 - dimensions.safe_margin for slot in slots)
    assert all(abs(slot.pose.y) <= dimensions.depth / 2 - dimensions.safe_margin for slot in slots)


def test_platform_pose_mismatch_blocks_place():
    anchor = DeliveryPlatformPose(
        DeliveryPose(1.0, 2.0, 0.7, 0.0, 0.0, 0.0, "world"),
        "PUBLIC_SENSOR_CALIBRATION", 1.0, 0.9,
    )
    observation = PlatformObservation(
        DeliveryPose(1.3, 2.0, 0.7, 0.0, 0.0, 0.0, "world"), 2.0, 0.9,
    )
    match = DeliveryPlatformCalibrator.validate_observation(anchor, observation)
    assert not match.matches
    result = DeliveryVerification().evaluate(
        DeliveryEvidence("kele-1", "slot_1", True, True, True, True, True,
                         gripper_open_after=True, arm_retreated=True,
                         observed_slot_id="slot_1", platform_pose_matches=False)
    )
    assert result.reason == "DELIVERY_PLATFORM_MISMATCH"


def test_wrong_slot_occupancy_not_confirmed():
    result = DeliveryVerification().evaluate(
        DeliveryEvidence("kele-1", "slot_1", True, True, True, True, True,
                         gripper_open_after=True, arm_retreated=True,
                         observed_slot_id="slot_2", platform_pose_matches=True)
    )
    assert result.status is DeliveryVerificationStatus.FAILED
    assert result.reason == "WRONG_SLOT_OCCUPANCY"


def test_confirmed_delivery_requires_robot_empty():
    result = DeliveryVerification().evaluate(
        DeliveryEvidence("kele-1", "slot_1", True, True, True, True, False,
                         gripper_open_after=True, arm_retreated=True,
                         observed_slot_id="slot_1", platform_pose_matches=True)
    )
    assert result.status is not DeliveryVerificationStatus.CONFIRMED
