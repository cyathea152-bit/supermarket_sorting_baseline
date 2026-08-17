"""Validated parser for ``/supermarket_sorting/task`` messages."""

from __future__ import annotations

import json
from dataclasses import dataclass


SUPPORTED_KINDS = frozenset(
    {
        "sanmingzhi",
        "heweidao",
        "shupian",
        "zhijin",
        "maidong",
        "kouxiangtang",
        "pingguo",
        "chengzi",
        "kele",
    }
)


class TaskMessageError(ValueError):
    """Raised when a task message violates schema version 1."""


@dataclass(frozen=True)
class TaskTarget:
    target_id: str
    kind: str


@dataclass(frozen=True)
class TaskMessage:
    schema_version: int
    run_prefix: str
    count: int
    targets: tuple[TaskTarget, ...]


def _non_empty_string(value: object, field: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise TaskMessageError(f"{field} must be a non-empty string")
    return value


def parse_task_message(json_text: str) -> TaskMessage:
    """Parse and fully validate a schema-version-1 task JSON string."""

    if not isinstance(json_text, str):
        raise TaskMessageError("task payload must be a UTF-8 JSON string")
    try:
        payload = json.loads(json_text)
    except (json.JSONDecodeError, UnicodeError) as exc:
        raise TaskMessageError(f"invalid task JSON: {exc}") from exc
    if not isinstance(payload, dict):
        raise TaskMessageError("task JSON root must be an object")

    schema_version = payload.get("schema_version")
    if type(schema_version) is not int or schema_version != 1:
        raise TaskMessageError("schema_version must be integer 1")
    run_prefix = _non_empty_string(payload.get("run_prefix"), "run_prefix")

    count = payload.get("count")
    if type(count) is not int or count < 0:
        raise TaskMessageError("count must be a non-negative integer")
    raw_targets = payload.get("targets")
    if not isinstance(raw_targets, list):
        raise TaskMessageError("targets must be an array")
    if count != len(raw_targets):
        raise TaskMessageError(
            f"count mismatch: declared {count}, received {len(raw_targets)} targets"
        )

    targets: list[TaskTarget] = []
    seen_ids: set[str] = set()
    for index, raw_target in enumerate(raw_targets):
        if not isinstance(raw_target, dict):
            raise TaskMessageError(f"targets[{index}] must be an object")
        target_id = _non_empty_string(raw_target.get("id"), f"targets[{index}].id")
        kind = _non_empty_string(raw_target.get("kind"), f"targets[{index}].kind")
        if target_id in seen_ids:
            raise TaskMessageError(f"duplicate target id: {target_id}")
        if kind not in SUPPORTED_KINDS:
            raise TaskMessageError(f"unsupported target kind: {kind}")
        seen_ids.add(target_id)
        targets.append(TaskTarget(target_id=target_id, kind=kind))

    return TaskMessage(
        schema_version=schema_version,
        run_prefix=run_prefix,
        count=count,
        targets=tuple(targets),
    )

