import json

import pytest

from core.task_message import TaskMessageError, parse_task_message


def task_payload(targets):
    return json.dumps(
        {
            "schema_version": 1,
            "run_prefix": "run_test",
            "count": len(targets),
            "targets": targets,
        }
    )


def test_valid_five_target_task():
    message = parse_task_message(
        task_payload(
            [
                {"id": "a", "kind": "kele"},
                {"id": "b", "kind": "pingguo"},
                {"id": "c", "kind": "chengzi"},
                {"id": "d", "kind": "zhijin"},
                {"id": "e", "kind": "maidong"},
            ]
        )
    )
    assert message.count == 5
    assert [target.target_id for target in message.targets] == list("abcde")


def test_duplicate_kind_is_allowed():
    message = parse_task_message(
        task_payload([{"id": "a", "kind": "kele"}, {"id": "b", "kind": "kele"}])
    )
    assert [target.kind for target in message.targets] == ["kele", "kele"]


def test_duplicate_target_id_is_rejected():
    with pytest.raises(TaskMessageError, match="duplicate target id"):
        parse_task_message(
            task_payload([{"id": "a", "kind": "kele"}, {"id": "a", "kind": "kele"}])
        )


def test_count_mismatch_is_rejected():
    payload = json.loads(task_payload([{"id": "a", "kind": "kele"}]))
    payload["count"] = 2
    with pytest.raises(TaskMessageError, match="count mismatch"):
        parse_task_message(json.dumps(payload))


def test_unknown_kind_is_rejected():
    with pytest.raises(TaskMessageError, match="unsupported target kind"):
        parse_task_message(task_payload([{"id": "a", "kind": "unknown"}]))


def test_missing_location_id_is_allowed():
    message = parse_task_message(task_payload([{"id": "a", "kind": "kele"}]))
    assert message.targets[0].target_id == "a"


def test_target_id_is_not_parsed_as_position():
    target_id = "item_run_01_shelf_D_L2_x0.9_y3.2"
    message = parse_task_message(task_payload([{"id": target_id, "kind": "kele"}]))
    assert message.targets[0].target_id == target_id
    assert vars(message.targets[0]) == {"target_id": target_id, "kind": "kele"}

