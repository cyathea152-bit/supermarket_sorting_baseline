"""Pure state coordinator for parsed task messages."""

from __future__ import annotations

from core.task.target import Target, TargetStatus
from core.task.task import Task, TaskStatus
from core.task_message import TaskMessage, parse_task_message


class TaskTransitionError(ValueError):
    """Raised for invalid task workflow transitions."""


_ALLOWED_TRANSITIONS: dict[TargetStatus, frozenset[TargetStatus]] = {
    TargetStatus.WAITING: frozenset({TargetStatus.SEARCHING, TargetStatus.FAILED}),
    TargetStatus.SEARCHING: frozenset({TargetStatus.FOUND, TargetStatus.FAILED}),
    TargetStatus.FOUND: frozenset(
        {TargetStatus.SEARCHING, TargetStatus.PICKING, TargetStatus.FAILED}
    ),
    TargetStatus.PICKING: frozenset(
        {TargetStatus.FOUND, TargetStatus.DELIVERING, TargetStatus.FAILED}
    ),
    TargetStatus.DELIVERING: frozenset({TargetStatus.DONE, TargetStatus.FAILED}),
    TargetStatus.FAILED: frozenset({TargetStatus.SEARCHING}),
    TargetStatus.DONE: frozenset(),
}


class TaskManager:
    """Manage task state only; it has no ROS publisher or motion interface."""

    def __init__(self) -> None:
        self.task: Task | None = None

    def load_message(self, json_text: str) -> Task:
        return self.load_parsed_message(parse_task_message(json_text))

    def load_parsed_message(self, message: TaskMessage) -> Task:
        task = Task(
            task_id=message.run_prefix,
            targets=[
                Target(id=target.target_id, kind=target.kind, quantity=1)
                for target in message.targets
            ],
        )
        return self.load_task(task)

    def load_task(self, task: Task) -> Task:
        if not isinstance(task, Task):
            raise TypeError("task must be a Task")
        self.task = task
        return task

    @property
    def current_target(self) -> Target | None:
        return None if self.task is None else self.task.current_target

    def start(self) -> Target | None:
        task = self._require_task()
        if task.current_target is not None:
            return task.current_target
        target = self._select_next_waiting()
        if target is None:
            task.status = TaskStatus.DONE if not task.targets else TaskStatus.FAILED
            return None
        self._set_target_status(target, TargetStatus.SEARCHING)
        return target

    def transition_current(self, new_status: TargetStatus | str) -> Target:
        task = self._require_task()
        target = task.current_target
        if target is None:
            raise TaskTransitionError("task has no current target")
        status = new_status if isinstance(new_status, TargetStatus) else TargetStatus(new_status)
        self._set_target_status(target, status)
        if status is TargetStatus.DONE:
            task.current_target_index = None
            next_target = self._select_next_waiting()
            if next_target is None:
                task.status = (
                    TaskStatus.DONE
                    if all(item.status is TargetStatus.DONE for item in task.targets)
                    else TaskStatus.FAILED
                )
            else:
                self._set_target_status(next_target, TargetStatus.SEARCHING)
        return target

    def fail_current(self, *, retry: bool = False) -> Target:
        task = self._require_task()
        target = task.current_target
        if target is None:
            raise TaskTransitionError("task has no current target")
        self._set_target_status(target, TargetStatus.FAILED)
        if retry:
            self._set_target_status(target, TargetStatus.SEARCHING)
            return target
        task.current_target_index = None
        next_target = self._select_next_waiting()
        if next_target is None:
            task.status = TaskStatus.FAILED
        else:
            self._set_target_status(next_target, TargetStatus.SEARCHING)
        return target

    def retry_target(self, target_id: str) -> Target:
        task = self._require_task()
        if task.current_target is not None:
            raise TaskTransitionError("cannot retry while another target is active")
        for index, target in enumerate(task.targets):
            if target.id == target_id:
                if target.status is not TargetStatus.FAILED:
                    raise TaskTransitionError("only failed targets can be retried")
                task.current_target_index = index
                self._set_target_status(target, TargetStatus.SEARCHING)
                return target
        raise KeyError(target_id)

    def _select_next_waiting(self) -> Target | None:
        task = self._require_task()
        for index, target in enumerate(task.targets):
            if target.status is TargetStatus.WAITING:
                task.current_target_index = index
                return target
        return None

    def _set_target_status(self, target: Target, status: TargetStatus) -> None:
        if status is not target.status and status not in _ALLOWED_TRANSITIONS[target.status]:
            raise TaskTransitionError(
                f"invalid target transition: {target.status.value} -> {status.value}"
            )
        target.status = status
        self._require_task().status = TaskStatus(status.value)

    def _require_task(self) -> Task:
        if self.task is None:
            raise TaskTransitionError("no task has been loaded")
        return self.task
