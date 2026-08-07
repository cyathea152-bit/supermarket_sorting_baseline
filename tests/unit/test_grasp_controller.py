import inspect

from core.perception import ObjectPose
from manipulation import (
    GraspController,
    GraspEvidence,
    GraspPhase,
    GraspPrecheck,
    GraspProfileDatabase,
    MotionInterlock,
    VerificationStatus,
)
from semantic_map import ObjectInstance, ObjectStatus, aruco_id_to_slot


def instance(status=ObjectStatus.GRASPABLE):
    return ObjectInstance(
        "kele-1",
        "kele",
        ObjectPose(1.0, 2.0, 0.9, "world", 5.0, 0.9),
        0.9,
        5.0,
        status,
        aruco_id=4,
        slot_key="A_L2_C2",
        slot_association_confidence=0.9,
        slot_association_timestamp=5.0,
    )


def precheck(**overrides):
    values = dict(
        observed_aruco_id=4,
        observed_kind="kele",
        pose_fresh=True,
        ik_solution=(0.1,) * 7,
        timestamp=5.0,
    )
    values.update(overrides)
    return GraspPrecheck(**values)


def controller(**kwargs):
    return GraspController(GraspProfileDatabase.load(), **kwargs)


def advance_to_close(grasp):
    assert grasp.allow_object_approach().success
    assert grasp.confirm_item().success
    assert grasp.prepare_object().success
    assert grasp.open_gripper().success
    assert grasp.approach_object().success
    assert grasp.issue_close((0.08,)).success


def test_grasp_requires_fresh_verification():
    result = controller().start(instance(), aruco_id_to_slot(4), precheck=precheck(pose_fresh=False))
    assert not result.success
    assert result.reason == "STALE_POSE"


def test_wrong_aruco_aborts_grasp():
    result = controller().start(instance(), aruco_id_to_slot(4), precheck=precheck(observed_aruco_id=5))
    assert not result.success and result.reason == "WRONG_ARUCO"


def test_wrong_kind_aborts_grasp():
    result = controller().start(instance(), aruco_id_to_slot(4), precheck=precheck(observed_kind="zhijin"))
    assert not result.success and result.reason == "WRONG_KIND"


def test_empty_ik_aborts_grasp():
    result = controller().start(instance(), aruco_id_to_slot(4), precheck=precheck(ik_solution=None))
    assert not result.success and result.reason == "IK_UNREACHABLE"
    assert result.command is None


def test_close_command_alone_is_not_success():
    grasp = controller()
    assert grasp.start(instance(), aruco_id_to_slot(4), precheck=precheck()).success
    advance_to_close(grasp)
    result = grasp.verify_grasp(GraspEvidence(close_command_sent=True))
    assert result.status is VerificationStatus.UNCERTAIN
    assert not grasp.transport_allowed


def test_uncertain_grasp_prevents_transport():
    lock = MotionInterlock()
    grasp = controller(interlock=lock)
    assert grasp.start(instance(), aruco_id_to_slot(4), precheck=precheck()).success
    advance_to_close(grasp)
    grasp.verify_grasp(GraspEvidence(close_command_sent=True, nonzero_gripper_gap=True))
    assert lock.locked
    assert grasp.phase is GraspPhase.VERIFY_GRASP
    assert not grasp.transport_allowed


def test_confirmed_grasp_allows_transport():
    item = instance()
    grasp = controller()
    grasp.start(item, aruco_id_to_slot(4), precheck=precheck())
    advance_to_close(grasp)
    result = grasp.verify_grasp(
        GraspEvidence(
            gripper_position=0.2,
            close_command_sent=True,
            nonzero_gripper_gap=True,
            source_slot_empty=True,
            object_lifted=True,
            held_after_lift=True,
            object_follow_confirmed=True,
        )
    )
    assert result.status is VerificationStatus.CONFIRMED
    assert grasp.transport_allowed
    assert item.status is ObjectStatus.PICKED


def test_failed_grasp_releases_reservations():
    released = []
    item = instance(ObjectStatus.RESERVED)
    item.reservation_id = "reservation-1"
    grasp = controller(release_reservation=lambda value: released.append(value.instance_id))
    grasp.start(item, aruco_id_to_slot(4), precheck=precheck())
    advance_to_close(grasp)
    result = grasp.verify_grasp(
        GraspEvidence(close_command_sent=True, object_lifted=False)
    )
    assert result.status is VerificationStatus.FAILED
    assert item.status is ObjectStatus.FAILED_FOR_PICK
    assert item.reservation_id is None
    assert released == ["kele-1"]


def test_manipulation_never_publishes_cmd_vel():
    import manipulation.grasp_controller as module

    source = inspect.getsource(module)
    assert "create_publisher" not in source
    assert '"/cmd_vel"' not in source


def test_manipulation_lock_blocks_navigation_desired():
    lock = MotionInterlock()
    lock.engage("GRASP")
    assert lock.filter_desired(0.45, 1.0) == (0.0, 0.0)
    lock.release()
    assert lock.filter_desired(0.2, -0.1) == (0.2, -0.1)
