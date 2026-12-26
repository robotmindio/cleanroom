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
from typing import Any

import yaml

from lekiwi_rmf.task_journal import TERMINAL

logger = logging.getLogger(__name__)

EXACT_M = 1e-6
DEFAULT_SUBMIT = '/submit_task'
DEFAULT_CANCEL = '/cancel_task'
DEFAULT_SUMMARY = '/task_summary'
RMF_EXECUTOR_PREFIX = 'rmf:'
REPLY_TIMEOUT_SEC = 2.0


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
        submit_service: str = DEFAULT_SUBMIT,
        cancel_service: str = DEFAULT_CANCEL,
        summary_topic: str = DEFAULT_SUMMARY,
    ) -> None:
        self._states: dict[str, int] = {}
        self._submit_client = None
        self._cancel_client = None
        self._terminal: dict[int, str] = {}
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

    def submit(self, waypoint: str, requester: str) -> Any | None:
        if not self.available():
            return None
        from rmf_task_msgs.msg import Station, TaskDescription, TaskType

        description = TaskDescription()
        description.task_type.type = TaskType.TYPE_STATION
        description.station = Station(place_name=waypoint)
        request = self._submit_client.srv_type.Request(requester=requester, description=description)
        return self._submit_client.call_async(request)

    def cancel(self, task_id: str, requester: str) -> Any | None:
        if self._cancel_client is None or not self._cancel_client.service_is_ready():
            return None
        request = self._cancel_client.srv_type.Request(requester=requester, task_id=task_id)
        return self._cancel_client.call_async(request)

    def drop_cancel(self, future):
        self._cancel_client.remove_pending_request(future)
        future.cancel()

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
        task_id = message.task_profile.task_id
        if message.task_id and message.task_id != task_id:
            return
        if task_id and self._states.get(task_id) not in self._terminal:
            self._states[task_id] = int(message.state)


class RmfTaskExecutor:
    """Advance delegated journal entries using RMF receipts, including after a restart."""

    def __init__(self, journal, update, stopped):
        self._journal = journal
        self._update = update
        self._stopped = stopped
        self._terminal_since = {}
        self._submissions = {}
        self._cancellations = {}
        self._cancel_acknowledged = set()

    def _dispatch(self, row, rmf, now):
        identifier = row['id']
        effective = json.loads(row['result']).get('_task', {}).get('effective_parameters') or {}
        waypoint = effective.get('waypoint')
        if not waypoint or not row['owner'] or rmf is None or not rmf.available():
            self._update(identifier, 'failed', 'RMF request owner, waypoint or dispatcher unavailable before submission',
                         code='executor_error')
            return False
        # The dispatcher assigns the ID in its reply. A lost response may still have started a task.
        self._journal.mark_dispatched(identifier, RMF_EXECUTOR_PREFIX)
        try:
            future = rmf.submit(waypoint, row['owner'])
        except (RuntimeError, OSError) as error:
            logger.warning(f'RMF submission unconfirmed: {error}')
            self._update(identifier, 'unknown', 'RMF submission transport failed', code='acceptance_unconfirmed')
            return False
        if future is None:
            self._update(identifier, 'failed', 'RMF dispatcher unavailable before submit request', code='executor_error')
            return False
        self._submissions[identifier] = future, now
        return False

    def _read_submission(self, identifier, now):
        future, sent = self._submissions[identifier]
        if not future.done():
            if now - sent >= REPLY_TIMEOUT_SEC:
                # Keep this exact request's Future. A late receipt is the only way to learn its ID.
                self._update(identifier, 'unknown', 'RMF submission reply pending', code='acceptance_unconfirmed')
            return False
        self._submissions.pop(identifier)
        try:
            reply = future.result()
        except (RuntimeError, OSError) as error:
            logger.warning(f'RMF submission unconfirmed: {error}')
            reply = None
        if reply is None or (reply.success and not reply.task_id):
            self._update(identifier, 'unknown', 'RMF accepted task ID unconfirmed', code='acceptance_unconfirmed')
            return False
        if not reply.success:
            self._update(identifier, 'failed', reply.message or 'RMF refused the task', code='goal_rejected')
            return False
        self._journal.record_executor_id(identifier, RMF_EXECUTOR_PREFIX + reply.task_id)
        row = self._journal.row(identifier)
        if not row['cancel_requested']:
            self._update(identifier, 'running', f'RMF station task {reply.task_id}')
        else:
            self._update(identifier, 'canceling', f'RMF station task {reply.task_id} awaiting cancellation')
        return True

    def _cancel_task(self, rmf, identifier, rmf_task, now):
        future, sent = self._cancellations.get(identifier, (None, -math.inf))
        if future is not None:
            if not future.done():
                if now - sent < REPLY_TIMEOUT_SEC:
                    return
                rmf.drop_cancel(future)
            else:
                try:
                    reply = future.result()
                    if reply is not None and reply.success and identifier not in self._cancel_acknowledged:
                        self._journal.event(identifier, 'rmf_cancel_acknowledged', {'task_id': rmf_task})
                        self._cancel_acknowledged.add(identifier)
                except (RuntimeError, OSError) as error:
                    logger.warning(f'RMF cancellation unconfirmed for task {rmf_task}: {error}')
            self._cancellations[identifier] = None, sent
        if now - sent >= REPLY_TIMEOUT_SEC:
            try:
                self._cancellations[identifier] = rmf.cancel(rmf_task, 'task_api'), now
            except (RuntimeError, OSError) as error:
                logger.warning(f'RMF cancellation unconfirmed for task {rmf_task}: {error}')
                self._cancellations[identifier] = None, now

    def advance(self, row, now, rmf, enabled):
        """Return whether execution was observed, and release resources only on terminal proof."""
        identifier = row['id']
        if not row['dispatched']:
            if row['cancel_requested']:
                self._update(identifier, 'canceled', 'canceled before RMF submission', code='canceled_before_dispatch')
            elif not enabled:
                self._update(identifier, 'failed', 'navigation disabled before RMF submission', code='capability_disabled')
            else:
                return self._dispatch(row, rmf, now)
            return False
        if identifier in self._submissions:
            return self._read_submission(identifier, now)
        executor_id = row['server_id']
        rmf_task = executor_id[len(RMF_EXECUTOR_PREFIX):] if executor_id.startswith(RMF_EXECUTOR_PREFIX) else ''
        if rmf is None or not rmf_task:
            detail = ('RMF task ID unknown; execution may still be active' if not rmf_task
                      else 'RMF dispatcher unavailable; termination unconfirmed')
            self._update(identifier, 'unknown', detail, code='result_unconfirmed')
            return False
        state = rmf.state(rmf_task)
        if state in TERMINAL:
            terminal_at = self._terminal_since.setdefault(identifier, now)
            if not self._stopped(terminal_at, now):
                self._update(identifier, 'unknown', 'RMF reported terminal; awaiting local base stop evidence',
                             result={'rmf_task_id': rmf_task, 'rmf_terminal_state': state},
                             code='base_stop_unconfirmed')
                return False
            self._terminal_since.pop(identifier, None)
            self._update(identifier, state, f'RMF task {rmf_task} {state}',
                         result={'rmf_task_id': rmf_task, 'base_stopped': True})
            rmf.drop(rmf_task)
            pending, _ = self._cancellations.pop(identifier, (None, 0.0))
            if pending is not None and not pending.done():
                rmf.drop_cancel(pending)
            self._cancel_acknowledged.discard(identifier)
        elif row['cancel_requested']:
            self._cancel_task(rmf, identifier, rmf_task, now)
        return state is not None and state not in TERMINAL


__all__ = ['RmfNavigation', 'RmfTaskExecutor', 'load_waypoints', 'name_for_pose']
