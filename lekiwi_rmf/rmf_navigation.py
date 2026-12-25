"""RMF delegation for the task API's ``navigate``.

When RMF owns the base, TaskApi does not send Nav2 goals: it submits a station
task to the RMF dispatcher and follows the task summary. RMF's world model is a
waypoint graph, so a free pose is refused rather than silently routed around
traffic management.
"""

from __future__ import annotations

import json
import logging
import math
from pathlib import Path
import re
import time
from typing import Any

import yaml

from lekiwi_rmf.task_journal import TERMINAL

logger = logging.getLogger(__name__)

EXACT_M = 1e-6
DEFAULT_SUBMIT = '/submit_task'
DEFAULT_CANCEL = '/cancel_task'
DEFAULT_SUMMARY = '/task_summary'
RMF_EXECUTOR_PREFIX = 'rmf:'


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

    def submit(self, waypoint: str, requester: str) -> tuple[bool | None, str, str]:
        if not self.available():
            return False, '', 'RMF dispatcher unavailable'
        from rmf_task_msgs.msg import Station, TaskDescription, TaskType

        description = TaskDescription()
        description.task_type.type = TaskType.TYPE_STATION
        description.station = Station(place_name=waypoint)
        request = self._submit_client.srv_type.Request(requester=requester, description=description)
        try:
            response = self._call(self._submit_client, request)
        except RuntimeError as error:
            logger.warning(f'RMF submission unconfirmed: {error}')
            return None, '', 'RMF dispatcher transport failed'
        if response is None:
            return None, '', 'RMF dispatcher did not answer; execution may still be active'
        if not response.success:
            return False, '', response.message or 'RMF refused the task'
        return True, response.task_id, response.message or ''

    def cancel(self, task_id: str, requester: str) -> bool:
        if self._cancel_client is None or not self._cancel_client.service_is_ready():
            return False
        request = self._cancel_client.srv_type.Request(requester=requester, task_id=task_id)
        try:
            response = self._call(self._cancel_client, request)
        except RuntimeError as error:
            logger.warning(f'RMF cancel request unconfirmed for task {task_id}: {error}')
            return False
        return bool(response is not None and response.success)

    def state(self, task_id: str) -> str | None:
        state = self._states.get(task_id)
        if state is None:
            return None
        if state in self._terminal:
            return self._terminal[state]
        if state == self._TaskSummary.STATE_ACTIVE:
            return 'running'
        if state in (self._TaskSummary.STATE_PENDING, self._TaskSummary.STATE_QUEUED):
            return 'queued'
        return None

    def drop(self, task_id: str) -> None:
        self._states.pop(task_id, None)

    def _summary(self, message: Any) -> None:
        task_id = message.task_profile.task_id or message.task_id
        if task_id and self._states.get(task_id) not in self._terminal:
            self._states[task_id] = int(message.state)


class RmfTaskExecutor:
    """Advance delegated journal entries using RMF receipts, including after a restart."""

    def __init__(self, journal, update, waypoints):
        self._journal = journal
        self._update = update
        self._waypoints = waypoints
        self._cancel_retry: dict[str, float] = {}

    @staticmethod
    def owns(row, configured):
        server = row['server_id']
        if server.startswith(RMF_EXECUTOR_PREFIX):
            return True
        backend = json.loads(row['result']).get('_task', {}).get('navigation_backend')
        if backend is not None:
            return backend == 'rmf'
        if row['dispatched']:
            # Older releases stored bare RMF task names and hexadecimal DDS server GIDs.
            return bool(server and not re.fullmatch('[0-9a-f]+', server))
        return configured

    def _dispatch(self, row, rmf):
        identifier = row['id']
        effective = json.loads(row['result']).get('_task', {}).get('effective_parameters') or {}
        waypoint = effective.get('waypoint')
        if not waypoint:
            waypoint = name_for_pose(self._waypoints, effective.get('x', 0.0), effective.get('y', 0.0))
        if not waypoint or rmf is None or not rmf.available():
            self._update(identifier, 'failed', 'RMF dispatcher or waypoint unavailable before submission',
                         code='executor_error')
            return False
        # The dispatcher assigns the ID in its reply. A lost response may still have started a task.
        self._journal.mark_dispatched(identifier, RMF_EXECUTOR_PREFIX)
        ok, rmf_task, detail = rmf.submit(waypoint, row['owner'] or 'task_api')
        if ok is False:
            self._update(identifier, 'failed', detail or 'RMF refused the task', code='executor_error')
        elif ok is None or not rmf_task:
            self._update(identifier, 'unknown', detail or 'RMF submission has no confirmed task ID',
                         code='acceptance_unconfirmed')
        else:
            self._journal.record_executor_id(identifier, RMF_EXECUTOR_PREFIX + rmf_task)
            self._update(identifier, 'running', f'RMF station task {rmf_task}')
            return True
        return False

    def advance(self, row, now, rmf, enabled):
        """Return whether execution was observed, and release resources only on terminal proof."""
        identifier = row['id']
        if not row['dispatched']:
            if row['cancel_requested']:
                self._update(identifier, 'canceled', 'canceled before RMF submission', code='canceled_before_dispatch')
            elif not enabled:
                self._update(identifier, 'failed', 'navigation disabled before RMF submission', code='capability_disabled')
            else:
                return self._dispatch(row, rmf)
            return False
        rmf_task = row['server_id'].removeprefix(RMF_EXECUTOR_PREFIX)
        if rmf is None or not rmf_task:
            detail = ('RMF task ID unknown; execution may still be active' if not rmf_task
                      else 'RMF dispatcher unavailable; termination unconfirmed')
            self._update(identifier, 'unknown', detail, code='result_unconfirmed')
            return False
        state = rmf.state(rmf_task)
        if state in TERMINAL:
            self._update(identifier, state, f'RMF task {rmf_task} {state}', result={'rmf_task_id': rmf_task})
            rmf.drop(rmf_task)
            self._cancel_retry.pop(identifier, None)
        elif row['cancel_requested'] and now >= self._cancel_retry.get(identifier, 0):
            accepted = rmf.cancel(rmf_task, 'task_api')
            self._cancel_retry[identifier] = math.inf if accepted else now + 1.0
        return state is not None and state not in TERMINAL


__all__ = ['RmfNavigation', 'RmfTaskExecutor', 'load_waypoints', 'name_for_pose']
