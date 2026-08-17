import inspect

from core.perception import ObjectPose
from delivery import DeliveryEvidence, DeliveryVerification, DeliveryVerificationStatus
from manipulation import (
    GraspController,
    GraspEvidence,
    GraspPrecheck,
    GraspProfileDatabase,
    MotionInterlock,
    VerificationStatus,
)
from mission import SingleItemMission
from semantic_map import ObjectInstance, ObjectStatus, aruco_id_to_slot

from tests.unit.test_single_item_mission import instance, mission


def graspable():
    value = ObjectInstance(
        "kele-1", "kele", ObjectPose(1.0, 2.0, 0.9, "world", 1.0, 0.9),
        0.9, 1.0, ObjectStatus.GRASPABLE,
        aruco_id=4, slot_key="A_L2_C2", slot_association_confidence=0.9,
    )
    return value


def test_wrong_aruco_deterministically_prevents_grasp():
    controller = GraspController(GraspProfileDatabase.load())
    result = controller.start(
        graspable(), aruco_id_to_slot(4),
        precheck=GraspPrecheck(5, "kele", True, (0.1,) * 7, 1.0),
    )
    assert not result.success and result.command is None


def test_stale_semantic_map_pose_prevents_grasp():
    controller = GraspController(GraspProfileDatabase.load())
    result = controller.start(
        graspable(), aruco_id_to_slot(4),
        precheck=GraspPrecheck(4, "kele", False, (0.1,) * 7, 5.0),
    )
    assert not result.success and result.reason == "STALE_POSE"


def test_close_without_object_never_marks_picked():
    item = graspable()
    controller = GraspController(GraspProfileDatabase.load())
    controller.start(item, aruco_id_to_slot(4), precheck=GraspPrecheck(4, "kele", True, (0.1,) * 7, 1.0))
    controller.allow_object_approach(); controller.confirm_item(); controller.prepare_object()
    controller.open_gripper(); controller.approach_object(); controller.issue_close()
    result = controller.verify_grasp(GraspEvidence(close_command_sent=True, object_lifted=False))
    assert result.status is VerificationStatus.FAILED
    assert item.status is not ObjectStatus.PICKED


def test_first_kele_does_not_confirm_second_kele_delivery():
    result = DeliveryVerification().evaluate(
        DeliveryEvidence("kele-2", "slot_2", True, True, True, None, True, observed_instance_id="kele-1", same_kind_visible=True)
    )
    assert result.status is DeliveryVerificationStatus.UNCERTAIN


def test_release_without_new_occupancy_is_uncertain():
    result = DeliveryVerification().evaluate(
        DeliveryEvidence("kele-1", "slot_1", True, True, True, None, True)
    )
    assert result.status is DeliveryVerificationStatus.UNCERTAIN


def test_nonzero_navigation_command_is_blocked_during_grasp():
    interlock = MotionInterlock()
    interlock.engage("GRASP")
    assert interlock.filter_desired(0.45, 1.2) == (0.0, 0.0)


def test_mission_never_publishes_velocity():
    import mission.single_item as module

    source = inspect.getsource(module)
    assert "create_publisher" not in source
    assert '"/cmd_vel"' not in source
