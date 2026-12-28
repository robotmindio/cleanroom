"""RMF delegation for the task API's ``navigate``.

Managed navigation submits a native fleet-adapter booking to this robot.
The booking uses the same UUID as the gateway journal attempt.
"""

from __future__ import annotations

import json
import logging
import math
import re
from types import SimpleNamespace
from pathlib import Path

import yaml

from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future

from lekiwi_rmf.srv import GetRmfTask
from lekiwi_rmf.task_journal import TERMINAL

logger = logging.getLogger(__name__)

EXACT_M = 1e-6
BOOKING = re.compile(r'lekiwi-[0-9a-f]{32}')
RMF_EXECUTOR_PREFIX = 'rmf:'
RECEIPTS_SERVICE = '/robot/rmf/task_receipt'
RECEIPTS_PORT = 18945
REPLY_TIMEOUT_SEC = 2.0
RMF_STATE = {
    'queued': 'queued', 'standby': 'queued', 'underway': 'running', 'delayed': 'running',
    'completed': 'succeeded', 'failed': 'failed', 'canceled': 'canceled', 'killed': 'canceled',
}


def fleet_identity(path):
    yaml_config = yaml.safe_load(Path(path).read_text())['rmf_fleet']
    fleet, robots = yaml_config['name'], yaml_config['robots']
    if not isinstance(fleet, str) or not fleet or not isinstance(robots, dict) or len(robots) != 1:
        raise ValueError('managed RMF needs a fleet configuration for exactly one robot')
    robot = next(iter(robots))
    if not isinstance(robot, str) or not robot:
        raise ValueError('managed RMF needs an explicit robot name')
    return fleet, robot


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
    """Read native booking receipts and cancel by the original booking identity."""

    def __init__(self, node, fleet_config):
        try:
            from rmf_task_msgs.msg import ApiRequest, ApiResponse
        except ImportError as error:
            raise RuntimeError('RMF navigation requires scripts/install.sh --with-rmf') from error

        self.fleet, self.robot = fleet_identity(fleet_config)
        self._node = node
        self._request_type = ApiRequest
        self._requests = self._publisher()
        qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(ApiResponse, '/task_api_responses', self._response, qos)
        self._receipts = node.create_client(GetRmfTask, RECEIPTS_SERVICE)
        self._replies = {}
        self._pending = {}
        self._reads = {}
        self._terminal = {}

    def _publisher(self):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         lifespan=Duration(seconds=1.0))
        return self._node.create_publisher(self._request_type, '/task_api_requests', qos)

    def available(self):
        return self._receipts.service_is_ready() and self._requests.get_subscription_count() > 1

    def _publish(self, identifier, payload):
        # RMF requires transient-local QoS. Retire the writer after this publication
        # so a newly discovered adapter cannot replay a previous booking from DDS.
        publisher = self._requests
        try:
            publisher.publish(self._request_type(request_id=identifier, json_msg=json.dumps(payload)))
            publisher.wait_for_all_acked(Duration(seconds=.3))
        finally:
            self._node.destroy_publisher(publisher)
            self._requests = self._publisher()

    def submit(self, booking, waypoint, requester):
        if not self.available():
            return False
        self._publish(
            booking,
            {'type': 'robot_task_request', 'fleet': self.fleet, 'robot': self.robot,
             'request': {'category': 'patrol', 'description': {'places': [waypoint], 'rounds': 1},
                         'requester': requester}},
        )
        return True

    def cancel(self, booking):
        if self._requests.get_subscription_count() <= 1:
            return None
        identifier = f'cancel-{booking}'
        future = self._pending[identifier] = Future()
        try:
            self._publish(identifier, {'type': 'cancel_task_request', 'task_id': booking})
        except (RuntimeError, OSError):
            self.drop_cancel(future)
            raise
        return future

    def drop_cancel(self, future):
        for key, pending in tuple(self._pending.items()):
            if pending is future:
                self._pending.pop(key)
        future.cancel()

    def _response(self, message):
        identifier = message.request_id
        if message.type != message.TYPE_RESPONDING or len(message.json_msg) > 65536:
            return
        if not BOOKING.fullmatch(identifier) and identifier not in self._pending:
            return
        try:
            body = json.loads(message.json_msg)
            accepted = body['success']
            if type(accepted) is not bool:
                return
            if BOOKING.fullmatch(identifier):
                if accepted:
                    state = body['state']
                    if (state['booking']['id'] != identifier
                            or state['assigned_to'] != {'group': self.fleet, 'name': self.robot}):
                        return
                self._replies[identifier] = accepted
                if len(self._replies) > 1024:
                    self._replies.pop(next(iter(self._replies)))
            else:
                self._pending.pop(identifier).set_result(SimpleNamespace(success=accepted))
        except (AttributeError, KeyError, TypeError, ValueError, RecursionError):
            logger.warning('ignored invalid RMF API response')

    def submission(self, booking):
        return self._replies.get(booking)

    def state(self, booking, now):
        if booking in self._terminal:
            return self._terminal[booking]
        future, sent = self._reads.get(booking, (None, -math.inf))
        if future is not None:
            if future.done():
                self._reads[booking] = None, sent
                try:
                    reply = future.result()
                except (RuntimeError, OSError) as error:
                    logger.warning(f'RMF receipt unavailable: {error}')
                else:
                    if reply.state in TERMINAL:
                        self._terminal[booking] = reply.state
                    return reply.state if reply.state in RMF_STATE.values() else None
            elif now - sent >= REPLY_TIMEOUT_SEC:
                self._receipts.remove_pending_request(future)
                future.cancel()
                self._reads[booking] = None, sent
            else:
                return None
        if now - sent >= .25 and self._receipts.service_is_ready():
            self._reads[booking] = self._receipts.call_async(GetRmfTask.Request(task_id=booking)), now
        return None

    def drop(self, booking):
        future, _ = self._reads.pop(booking, (None, 0.0))
        if future is not None:
            self._receipts.remove_pending_request(future)
            future.cancel()
        self._replies.pop(booking, None)
        self._terminal.pop(booking, None)


class RmfTaskExecutor:
    """Advance delegated journal entries using RMF receipts, including after a restart."""

    def __init__(self, journal, update, stopped):
        self._journal = journal
        self._update = update
        self._stopped = stopped
        self._terminal_since = {}
        self._sent_at = {}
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
        booking = 'lekiwi-' + bytes(row['goal_id']).hex()
        self._journal.mark_dispatched(identifier, RMF_EXECUTOR_PREFIX + booking)
        self._sent_at[identifier] = now
        try:
            submitted = rmf.submit(booking, waypoint, row['owner'])
        except (RuntimeError, OSError) as error:
            logger.warning(f'RMF submission unconfirmed: {error}')
            self._update(identifier, 'unknown', 'RMF submission transport failed', code='acceptance_unconfirmed')
            return False
        if not submitted:
            self._sent_at.pop(identifier, None)
            self._update(identifier, 'failed', 'RMF receiver unavailable before publication', code='executor_error')
        return False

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
                self._cancellations[identifier] = rmf.cancel(rmf_task), now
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
        expected = 'lekiwi-' + bytes(row['goal_id']).hex()
        if rmf is None or row['server_id'] != RMF_EXECUTOR_PREFIX + expected:
            self._update(identifier, 'unknown', 'RMF booking identity unproven; reservation retained',
                         code='result_unconfirmed')
            return False
        rmf_task = expected
        try:
            state = rmf.state(rmf_task, now)
        except (RuntimeError, OSError) as error:
            logger.warning(f'RMF receipt unavailable: {error}')
            state = None
        accepted = rmf.submission(rmf_task)
        if state is None and accepted is False and identifier in self._sent_at:
            self._sent_at.pop(identifier, None)
            rmf.drop(rmf_task)
            self._update(identifier, 'failed', 'RMF refused the exact booking', code='goal_rejected')
            return False
        if state in TERMINAL:
            terminal_at = self._terminal_since.setdefault(identifier, now)
            if not self._stopped(terminal_at, now):
                self._update(identifier, 'unknown', 'RMF reported terminal; awaiting local base stop evidence',
                             result={'rmf_task_id': rmf_task, 'rmf_terminal_state': state},
                             code='base_stop_unconfirmed')
                return False
            self._terminal_since.pop(identifier, None)
            self._sent_at.pop(identifier, None)
            self._update(identifier, state, f'RMF task {rmf_task} {state}',
                         result={'rmf_task_id': rmf_task, 'base_stopped': True})
            rmf.drop(rmf_task)
            pending, _ = self._cancellations.pop(identifier, (None, 0.0))
            if pending is not None and not pending.done():
                rmf.drop_cancel(pending)
            self._cancel_acknowledged.discard(identifier)
        elif row['cancel_requested']:
            self._cancel_task(rmf, identifier, rmf_task, now)
        elif state in ('running', 'queued') or accepted is True:
            if row['state'] != 'running':
                self._update(identifier, 'running', f'RMF booking {rmf_task} accepted')
        elif row['state'] not in ('unknown', 'running') and now - self._sent_at.get(identifier, -math.inf) >= REPLY_TIMEOUT_SEC:
            self._update(identifier, 'unknown', 'RMF booking has no acceptance or stop receipt',
                         code='acceptance_unconfirmed')
        return state in ('queued', 'running') or accepted is True


__all__ = ['RmfNavigation', 'RmfTaskExecutor', 'load_waypoints', 'name_for_pose']
