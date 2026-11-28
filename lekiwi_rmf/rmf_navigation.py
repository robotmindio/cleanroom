"""RMF delegation for the task API's ``navigate``.

When RMF owns the base, TaskApi does not send Nav2 goals: it submits a station
task to the RMF dispatcher and follows the task summary. RMF's world model is a
waypoint graph, so a free pose is refused rather than silently routed around
traffic management.
"""

from __future__ import annotations

import math
from pathlib import Path
import time
from typing import Any

import structlog
import yaml

logger = structlog.get_logger(__name__)

EXACT_M = 1e-6
DEFAULT_SUBMIT = '/submit_task'
DEFAULT_CANCEL = '/cancel_task'
DEFAULT_SUMMARY = '/task_summary'


def load_waypoints(path: str | Path | None) -> dict[str, tuple[float, float]]:
    """Named vertices of an RMF nav graph, keyed by place name."""
    if not path:
        return {}
    file = Path(path).expanduser()
    if not file.is_file():
        return {}
    document = yaml.safe_load(file.read_text(encoding='utf-8')) or {}
    levels = document.get('levels') or {}
    if not isinstance(levels, dict):
        return {}
    waypoints: dict[str, tuple[float, float]] = {}
    for level in levels.values():
        for vertex in (level or {}).get('vertices') or []:
            if not isinstance(vertex, list) or len(vertex) < 3 or not isinstance(vertex[2], dict):
                continue
            name = vertex[2].get('name')
            if not isinstance(name, str) or not name:
                continue
            try:
                waypoints[name] = (float(vertex[0]), float(vertex[1]))
            except (TypeError, ValueError):
                continue
    return waypoints


def name_for_pose(waypoints: dict[str, tuple[float, float]], x: float, y: float) -> str | None:
    """The waypoint a pose names exactly, or None."""
    for name, (wx, wy) in waypoints.items():
        if math.isclose(wx, x, abs_tol=EXACT_M) and math.isclose(wy, y, abs_tol=EXACT_M):
            return name
    return None


class RmfNavigation:
    """Station tasks and their summaries, over the RMF dispatcher's services."""

    def __init__(
        self,
        node: Any,
        executor: Any,
        nav_graph_path: str | Path | None = None,
        submit_service: str = DEFAULT_SUBMIT,
        cancel_service: str = DEFAULT_CANCEL,
        summary_topic: str = DEFAULT_SUMMARY,
        timeout: float = 2.0,
    ) -> None:
        self._node = node
        self._executor = executor
        self._timeout = timeout
        self._states: dict[str, int] = {}
        self._submit_client = None
        self._cancel_client = None
        self._terminal: dict[int, str] = {}
        self.waypoints = load_waypoints(nav_graph_path)
        try:
            from rmf_task_msgs.msg import TaskSummary
            from rmf_task_msgs.srv import CancelTask, SubmitTask
        except ImportError as error:
            logger.error(f'RMF delegation unavailable: {error}')
            return
        self._TaskSummary = TaskSummary
        self._terminal = {
            TaskSummary.STATE_COMPLETED: 'succeeded',
            TaskSummary.STATE_FAILED: 'failed',
            TaskSummary.STATE_CANCELED: 'canceled',
        }
        self._submit_client = node.create_client(SubmitTask, submit_service)
        self._cancel_client = node.create_client(CancelTask, cancel_service)
        node.create_subscription(TaskSummary, summary_topic, self._summary, 10)

    def available(self) -> bool:
        return self._submit_client is not None and self._submit_client.service_is_ready()

    def _call(self, client: Any, request: Any) -> Any | None:
        future = client.call_async(request)
        deadline = time.monotonic() + self._timeout
        while not future.done() and time.monotonic() < deadline:
            self._executor.spin_once(timeout_sec=0.05)
        if not future.done():
            client.remove_pending_request(future)
            return None
        return future.result()

    def submit(self, waypoint: str, requester: str) -> tuple[bool, str, str]:
        if not self.available():
            return False, '', 'RMF dispatcher unavailable'
        from rmf_task_msgs.msg import Station, TaskDescription, TaskType

        description = TaskDescription()
        description.task_type.type = TaskType.TYPE_STATION
        description.station = Station(place_name=waypoint)
        request = self._submit_client.srv_type.Request(requester=requester, description=description)
        response = self._call(self._submit_client, request)
        if response is None:
            return False, '', 'RMF dispatcher did not answer'
        if not response.success:
            return False, '', response.message or 'RMF refused the task'
        self._states[response.task_id] = self._TaskSummary.STATE_QUEUED
        return True, response.task_id, response.message or ''

    def cancel(self, task_id: str, requester: str) -> bool:
        if self._cancel_client is None or not self._cancel_client.service_is_ready():
            return False
        request = self._cancel_client.srv_type.Request(requester=requester, task_id=task_id)
        response = self._call(self._cancel_client, request)
        return bool(response is not None and response.success)

    def state(self, task_id: str) -> str | None:
        return self._terminal.get(self._states.get(task_id))

    def drop(self, task_id: str) -> None:
        self._states.pop(task_id, None)

    def _summary(self, message: Any) -> None:
        task_id = message.task_profile.task_id
        if task_id:
            self._states[task_id] = int(message.state)


__all__ = ['RmfNavigation', 'load_waypoints', 'name_for_pose']