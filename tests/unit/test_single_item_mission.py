import json

from core.perception import ObjectPose
from core.task import TaskManager, TargetStatus
from delivery import (
    DeliveryEvidence,
    DeliveryPlatformModel,
    DeliveryReservationManager,
    DeliveryVerification,
    DeliveryVerificationStatus,
)
from manipulation import GraspEvidence, GraspVerification, VerificationStatus
from mission import SingleItemMission, SingleItemState
from semantic_map import ObjectInstance, ObjectStatus


def task_manager():
    manager = TaskManager()
    manager.load_message(
        json.dumps(
            {
                "schema_version": 1,
                "run_prefix": "run_m4",
                "count": 1,
                "targets": [{"id": "target-1", "kind": "kele"}],
            }
        )
    )
    manager.start()
    return manager


def instance():
    return ObjectInstance(
        "kele-1",
        "kele",
        ObjectPose(1.0, 2.0, 0.9, "world", 1.0, 0.9),
        0.9,
        1.0,
        ObjectStatus.GRASPABLE,
    )


def confirmed_grasp():
    return GraspVerification().evaluate(
        GraspEvidence(
            close_command_sent=True,
            nonzero_gripper_gap=True,
            source_slot_empty=True,
            object_lifted=True,
            held_after_lift=True,
            object_follow_confirmed=True,
        )
    )


def confirmed_delivery(instance_id="kele-1", slot_id="slot_1"):
    return DeliveryVerification().evaluate(
        DeliveryEvidence(
            instance_id, slot_id, True, True, True, True, True,
            observed_instance_id=instance_id,
            gripper_open_after=True,
            arm_retreated=True,
            observed_slot_id=slot_id,
            platform_pose_matches=True,
        )
    )


def mission():
    model = DeliveryPlatformModel.load()
    return SingleItemMission(task_manager(), DeliveryReservationManager(model))


def test_complete_single_item_state_machine():
    cycle = mission()
    cycle.found(instance())
    cycle.reserve(grasp_family="cylindrical_bottle")
    cycle.navigate_to_pick()
    cycle.arrived_for_pick()
    cycle.begin_grasp()
    assert confirmed_grasp().status is VerificationStatus.CONFIRMED
    cycle.verify_grasp(confirmed_grasp())
    cycle.navigate_to_delivery()
    cycle.arrived_for_delivery()
    cycle.begin_place(slot_empty=True)
    result = confirmed_delivery(slot_id=cycle.reservation.slot_id)
    assert result.status is DeliveryVerificationStatus.CONFIRMED
    cycle.verify_delivery(result)
    assert cycle.state is SingleItemState.DONE
    assert cycle.task_manager.task.status.value == "DONE"


def test_uncertain_delivery_never_marks_task_done():
    cycle = mission()
    cycle.found(instance())
    cycle.reserve(grasp_family="cylindrical_bottle")
    cycle.navigate_to_pick()
    cycle.arrived_for_pick()
    cycle.begin_grasp()
    cycle.verify_grasp(confirmed_grasp())
    cycle.navigate_to_delivery()
    cycle.arrived_for_delivery()
    cycle.begin_place(slot_empty=True)
    uncertain = DeliveryVerification().evaluate(
        DeliveryEvidence("kele-1", cycle.reservation.slot_id, True, True, True, None, True)
    )
    cycle.verify_delivery(uncertain)
    assert cycle.state is SingleItemState.UNCERTAIN
    assert cycle.task_manager.task.status.value != "DONE"


def test_failed_instance_returns_target_to_search():
    cycle = mission()
    selected = instance()
    cycle.found(selected)
    cycle.reserve(grasp_family="cylindrical_bottle")
    cycle.navigate_to_pick()
    cycle.arrived_for_pick()
    cycle.begin_grasp()
    failed = GraspVerification().evaluate(
        GraspEvidence(close_command_sent=True, object_lifted=False)
    )
    cycle.verify_grasp(failed)
    assert cycle.state is SingleItemState.SEARCHING
    assert cycle.target.status is TargetStatus.SEARCHING
    assert selected.status is ObjectStatus.FAILED_FOR_PICK
    assert all(slot.status.value == "FREE" for slot in cycle.reservations.platform.slots)
