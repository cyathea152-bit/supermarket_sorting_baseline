import inspect
import json

import pytest

from core.task import TargetStatus, TaskManager, TaskStatus, TaskTransitionError


def payload(*targets):
    return json.dumps(
        {
            "schema_version": 1,
            "run_prefix": "run_m3",
            "count": len(targets),
            "targets": list(targets),
        }
    )


def test_task_state_transition():
    manager = TaskManager()
    task = manager.load_message(payload({"id": "one", "kind": "kele"}))
    assert manager.start().status is TargetStatus.SEARCHING
    manager.transition_current(TargetStatus.FOUND)
    manager.transition_current(TargetStatus.PICKING)
    manager.transition_current(TargetStatus.DELIVERING)
    manager.transition_current(TargetStatus.DONE)
    assert task.status is TaskStatus.DONE
    assert task.current_target is None


def test_multiple_targets():
    manager = TaskManager()
    task = manager.load_message(
        payload({"id": "one", "kind": "kele"}, {"id": "two", "kind": "pingguo"})
    )
    manager.start()
    for state in (
        TargetStatus.FOUND,
        TargetStatus.PICKING,
        TargetStatus.DELIVERING,
        TargetStatus.DONE,
    ):
        manager.transition_current(state)
    assert task.current_target.id == "two"
    assert task.current_target.status is TargetStatus.SEARCHING


def test_target_failure_recovery():
    manager = TaskManager()
    task = manager.load_message(
        payload({"id": "one", "kind": "kele"}, {"id": "two", "kind": "chengzi"})
    )
    manager.start()
    failed = manager.fail_current()
    assert failed.status is TargetStatus.FAILED
    assert task.current_target.id == "two"
    assert task.status is TaskStatus.SEARCHING


def test_invalid_transition_is_rejected():
    manager = TaskManager()
    manager.load_message(payload({"id": "one", "kind": "kele"}))
    manager.start()
    with pytest.raises(TaskTransitionError, match="invalid target transition"):
        manager.transition_current(TargetStatus.DONE)


def test_task_manager_does_not_publish_velocity():
    source = inspect.getsource(__import__("core.task.task_manager", fromlist=["TaskManager"]))
    assert "create_publisher" not in source
    assert "/cmd_vel" not in source
