#!/usr/bin/env python3
"""Pure task parsing and class-first visual target selection helpers."""

import json
from dataclasses import dataclass
from typing import Iterable, Optional


@dataclass(frozen=True)
class TaskTarget:
    task_id: str
    kind: Optional[str]


@dataclass(frozen=True)
class DetectionCandidate:
    class_name: str
    confidence: float
    bbox: tuple[float, float, float, float]
    source_index: int = -1


@dataclass(frozen=True)
class SelectionResult:
    task_kind: Optional[str]
    matching: tuple[DetectionCandidate, ...]
    selected: Optional[DetectionCandidate]
    status: str


def parse_task_targets(payload: str) -> tuple[TaskTarget, ...]:
    """Parse the public std_msgs/String JSON task list."""
    try:
        document = json.loads(payload)
    except (TypeError, json.JSONDecodeError) as exc:
        raise ValueError("task payload must be valid JSON") from exc
    if not isinstance(document, dict):
        raise ValueError("task payload must be a JSON object")
    targets = document.get("targets")
    if not isinstance(targets, list):
        raise ValueError("task payload must contain a targets list")

    parsed = []
    for index, target in enumerate(targets):
        if not isinstance(target, dict):
            raise ValueError(f"task targets[{index}] must be an object")
        task_id = target.get("id")
        kind = target.get("kind")
        parsed.append(
            TaskTarget(
                task_id=task_id if isinstance(task_id, str) else "",
                kind=kind if isinstance(kind, str) else None,
            )
        )
    return tuple(parsed)


def current_task_target(payload: str) -> Optional[TaskTarget]:
    """Return the first pending target from the published task list."""
    targets = parse_task_targets(payload)
    return targets[0] if targets else None


def select_target(
    task_kind: Optional[str],
    detections: Iterable[DetectionCandidate],
    valid_class_names: Iterable[str],
) -> SelectionResult:
    """Filter by exact class name first, then select highest confidence."""
    valid_names = frozenset(valid_class_names)
    if not isinstance(task_kind, str) or not task_kind:
        return SelectionResult(task_kind, (), None, "unsupported_kind")
    if task_kind not in valid_names:
        return SelectionResult(task_kind, (), None, "unsupported_kind")

    matching = tuple(
        detection for detection in detections
        if detection.class_name == task_kind
    )
    if not matching:
        return SelectionResult(task_kind, (), None, "no_match")
    selected = max(matching, key=lambda detection: detection.confidence)
    return SelectionResult(task_kind, matching, selected, "selected")


def filter_task_candidates(
    task_kind: Optional[str],
    detections: Iterable[DetectionCandidate],
    valid_class_names: Iterable[str],
) -> tuple[DetectionCandidate, ...]:
    """Return every exact-class task candidate without selecting a winner."""

    valid_names = frozenset(valid_class_names)
    if not isinstance(task_kind, str) or task_kind not in valid_names:
        return ()
    return tuple(item for item in detections if item.class_name == task_kind)
