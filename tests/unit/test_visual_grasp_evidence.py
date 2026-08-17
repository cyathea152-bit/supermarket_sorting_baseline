from manipulation import (
    CarryEvidence, CarryMonitor, CarryStatus, GraspEvidence, GraspVerification,
    ObjectFollowAnalyzer, ShelfVacancyAnalyzer, VerificationStatus, VisualPoseSample,
)


def follow_samples(object_moves=True):
    samples = []
    for index in range(5):
        ee = (0.5, 0.0, 0.8 + 0.02 * index)
        obj = (0.52, 0.0, 0.82 + (0.02 * index if object_moves else 0.0))
        samples.append(VisualPoseSample(1.0 + 0.1 * index, obj, ee))
    return samples


def test_close_gap_alone_is_uncertain():
    result = GraspVerification().evaluate(GraspEvidence(close_command_sent=True, nonzero_gripper_gap=True))
    assert result.status is VerificationStatus.UNCERTAIN


def test_object_follow_can_confirm_grasp():
    follow = ObjectFollowAnalyzer().evaluate(follow_samples())
    assert follow.confirmed
    result = GraspVerification().evaluate(
        GraspEvidence(close_command_sent=True, nonzero_gripper_gap=True,
                      pregrasp_target_confirmed=True, object_follow_confirmed=True,
                      object_lifted=True, held_after_lift=True, object_near_gripper=True)
    )
    assert result.status is VerificationStatus.CONFIRMED


def test_object_not_following_ee_rejects_grasp():
    follow = ObjectFollowAnalyzer().evaluate(follow_samples(object_moves=False))
    assert not follow.confirmed
    result = GraspVerification().evaluate(
        GraspEvidence(close_command_sent=True, nonzero_gripper_gap=True, object_follow_confirmed=False)
    )
    assert result.status is VerificationStatus.FAILED
    assert result.reason == "OBJECT_NOT_FOLLOWING_EE"


def test_shelf_vacancy_alone_is_not_enough():
    vacancy = ShelfVacancyAnalyzer().evaluate(
        target_detected_after=False, depth_before=(0.70, 0.71, 0.70),
        depth_after=(0.80, 0.81, 0.80), marker_stable=True,
    )
    assert vacancy.confirmed
    result = GraspVerification().evaluate(GraspEvidence(close_command_sent=True, source_slot_empty=True))
    assert result.status is VerificationStatus.UNCERTAIN


def test_object_remaining_in_slot_is_failed():
    result = GraspVerification().evaluate(
        GraspEvidence(close_command_sent=True, object_remaining_in_slot=True)
    )
    assert result.status is VerificationStatus.FAILED
    assert result.reason == "OBJECT_REMAINS_IN_SOURCE_SLOT"


def test_transport_hold_monitor():
    assert CarryMonitor().evaluate(CarryEvidence(True, True, True, False, False)).status is CarryStatus.HELD


def test_transport_loss_blocks_delivery():
    assert CarryMonitor().evaluate(CarryEvidence(True, False, True, False, True)).status is CarryStatus.LOST
