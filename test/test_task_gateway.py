"""Native ROS actions behind durable, reconnectable robot task services; no motors."""

import json
import sqlite3
import threading
import time
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from nav2_msgs.msg import CollisionMonitorState
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future

from lekiwi_rmf.action import Explore, Search
from lekiwi_rmf.exploration_owner_guard import ExplorationOwnerGuard
from lekiwi_rmf.srv import TaskApi
from lekiwi_rmf.task_capabilities import task_goal, task_values
from lekiwi_rmf.task_gateway import TaskGateway
from lekiwi_rmf.task_journal import TASK_API, TASK_API_SCHEMA


def wait(predicate, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError('ROS task operation did not complete')


@pytest.mark.parametrize('capability,parameters', [
    ('navigate', '{}'), ('navigate', '{"x":true,"y":0}'), ('navigate', '{"x":NaN,"y":0}'),
    ('navigate', '{"x":0,"y":0,"behavior_tree":"unsafe"}'), ('explore', '{"revisit_known":1}'),
    ('explore', '{"max_radius_m":-1}'), ('explore', '{"resume_task_id":"arbitrary"}'),
    ('explore', '[]'), ('drive', '{}'), ('navigate', ' ' * 4097),
    ('explore', '{"resume_task_id":"' + 'a' * 32 + '","max_radius_m":1}'),
    ('explore', '{"resume_task_id":"' + 'a' * 32 + '","max_duration_sec":1}'),
    ('explore', '[' * 1100 + '0' + ']' * 1100),
    ('search', '{}'), ('search', '{"query":""}'), ('search', '{"query":"   "}'), ('search', '{"query":7}'),
    ('search', '{"query":"' + 'x' * 129 + '"}'), ('search', '{"query":"a","max_travel_m":-1}'),
    ('search', '{"query":"a","minimum_blue_fraction":true}'),
    ('search', '{"query":"a","minimum_score":1.5}'),
    ('search', '{"query":"a","target_coverage":1.5}'), ('search', '{"query":"a","max_duration_sec":NaN}'),
    ('search', '{"query":"a","region":{"x":0,"y":0}}'), ('search', '{"query":"a","region":{"x":0,"y":0,"radius_m":0}}'),
    ('search', '{"query":"a","region":{"x":true,"y":0,"radius_m":1}}'), ('search', '{"query":"a","speed":1}'),
])
def test_invalid_goal(capability, parameters):
    with pytest.raises(ValueError):
        task_values(capability, parameters)


class Peers(Node):
    def __init__(self, context):
        super().__init__('task_peers', context=context)
        self.finish = False
        self.abort = False
        self.cause = None
        self.hold_cancel = False
        self.completed = []
        self.paused = False
        self.received = []
        self.requests = []
        self.acceptance_delay = 0.0
        self.permission = True
        self.collision_stop = False
        self.navigation_stopped = True
        self.publish_stationary_odom = False
        self.odom = self.create_publisher(Odometry, "/odom", 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.explore_defaults = self.create_publisher(String, '/robot/explore/defaults', latched)
        self.search_defaults = self.create_publisher(String, '/robot/search/defaults', latched)
        self.explore_defaults.publish(String(data='{"max_duration_sec":60,"max_radius_m":3}'))
        self.search_defaults.publish(String(data='{"max_duration_sec":60.0,"max_travel_m":20.0,"target_coverage":0.9}'))
        self.permission_pub = self.create_publisher(Bool, '/safety/base_motion_permitted',
                                                    latched)
        self.collision_pub = self.create_publisher(CollisionMonitorState, '/collision_monitor_state', 10)
        self.camera_pub = self.create_publisher(Image, '/camera/front/image_raw', 1)
        self.create_timer(0.05, self.safety)
        group = ReentrantCallbackGroup()
        self.navigation = ActionServer(self, NavigateToPose, '/navigate_to_pose', self.navigate,
                                       goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                       callback_group=group)
        self.exploration = ActionServer(self, Explore, '/robot/explore', self.explore,
                                        goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                        callback_group=group)
        self.searching = ActionServer(self, Search, '/robot/search', self.search,
                                      goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                      callback_group=group)

    def destroy_node(self):
        self.navigation.destroy()
        self.exploration.destroy()
        self.searching.destroy()
        return super().destroy_node()

    def safety(self):
        if self.publish_stationary_odom:
            message = Odometry()
            message.header.frame_id = 'odom'
            message.header.stamp = self.get_clock().now().to_msg()
            self.odom.publish(message)
        self.permission_pub.publish(Bool(data=self.permission))
        self.collision_pub.publish(CollisionMonitorState(
            action_type=CollisionMonitorState.STOP if self.collision_stop else CollisionMonitorState.DO_NOTHING,
            polygon_name='StopZone'))

    def accept(self, _request):
        from rclpy.action import GoalResponse
        time.sleep(self.acceptance_delay)
        return GoalResponse.ACCEPT

    def execute(self, goal, result, feedback):
        self.received.append(bytes(goal.goal_id.uuid))
        self.requests.append(goal.request)
        while not self.finish and (not goal.is_cancel_requested or self.hold_cancel):
            goal.publish_feedback(feedback())
            time.sleep(0.05)
        if goal.is_cancel_requested:
            goal.canceled()
        elif self.abort:
            goal.abort()
        else:
            goal.succeed()
        self.completed.append(bytes(goal.goal_id.uuid))
        return result

    def navigate(self, goal):
        return self.execute(goal, NavigateToPose.Result(), lambda: NavigateToPose.Feedback(current_pose=PoseStamped()))

    def search(self, goal):
        found = not self.abort
        return self.execute(goal, Search.Result(
            complete=found, outcome='found' if found else 'incapable' if self.cause else 'budget_exhausted', found=found,
            navigation_stopped=self.navigation_stopped,
            evidence_ids=['e' * 64] if found else [], coverage_fraction=0.25, target_coverage=0.9,
            message='finished', report_json=json.dumps({'statement': 'bounded by coverage', 'cause': self.cause})),
            lambda: Search.Feedback(stage='searching: viewpoint 1 (front)', coverage_fraction=0.1))

    def explore(self, goal):
        return self.execute(goal, Explore.Result(complete=not self.abort, message='finished',
                                                 navigation_stopped=self.navigation_stopped),
                            lambda: Explore.Feedback(stage='paused: StopZone' if self.paused else 'exploring_frontiers'))


@pytest.fixture
def system(tmp_path):
    context = Context()
    rclpy.init(context=context)
    peers = Peers(context)
    guard = ExplorationOwnerGuard(context=context)
    path = str(tmp_path / 'tasks.sqlite3')
    gateway = TaskGateway(context=context, parameter_overrides=[Parameter('database_path', value=path)])
    peers.gateway = gateway
    peers.guard = guard
    client = Node('task_client', context=context)
    executor = MultiThreadedExecutor(num_threads=6, context=context)
    for node in (peers, guard, client):
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    gateway_executor = SingleThreadedExecutor(context=context)
    gateway_executor.add_node(gateway)
    gateway_stopped = threading.Event()

    def spin_gateway():
        while not gateway_stopped.is_set():
            gateway_executor.spin_once(timeout_sec=0.05)

    def stop_gateway():
        gateway_stopped.set()
        gateway_executor.wake()
        gateway_thread.join(timeout=5)
        assert not gateway_thread.is_alive(), 'gateway executor did not stop'
        assert gateway_executor.shutdown(timeout_sec=5)

    gateway_thread = threading.Thread(target=spin_gateway, daemon=True)
    gateway_thread.start()
    services = {name: client.create_client(TaskApi, TASK_API[name]) for name in ('submit', 'status', 'cancel')}
    wait(lambda: all(service.service_is_ready() for service in services.values())
         and gateway._action_clients['explore'].server_is_ready()
         and gateway._exploration_defaults is not None and gateway._search_defaults is not None)

    def call(operation, **payload):
        request = TaskApi.Request(schema=TASK_API_SCHEMA, request_json=json.dumps(payload))
        future = services[operation].call_async(request)
        wait(future.done)
        reply = future.result()
        assert reply.schema == TASK_API_SCHEMA
        return SimpleNamespace(ok=reply.ok, error=reply.error, detail=reply.detail,
                               data=json.loads(reply.response_json))

    def status(identifier='task-1'):
        reply = call('status', task_id=identifier)
        assert reply.ok or reply.error == 'not_found'
        return reply.data.get('task')

    def start(capability='explore', parameters='{}', identifier='task-1'):
        return call('submit', task_id=identifier, capability=capability, parameters=json.loads(parameters),
                    owner='test/robot-task-gateway')

    def stop(identifier='task-1'):
        reply = call('cancel', task_id=identifier)
        assert reply.ok or reply.error == 'not_found'
        return reply.data if reply.ok else None

    def restart(allow_navigation=True, rmf=None):
        nonlocal gateway, gateway_executor, gateway_thread
        stop_gateway()
        gateway.destroy_node()
        gateway = TaskGateway(context=context, parameter_overrides=[
            Parameter('database_path', value=path), Parameter('allow_navigation', value=allow_navigation)])
        gateway._rmf = rmf
        gateway._base_authority = 'rmf' if rmf is not None else 'gateway'
        peers.gateway = gateway
        gateway_executor = SingleThreadedExecutor(context=context)
        gateway_executor.add_node(gateway)
        gateway_stopped.clear()
        gateway_thread = threading.Thread(target=spin_gateway, daemon=True)
        gateway_thread.start()
        wait(lambda: services['submit'].service_is_ready() and gateway._exploration_defaults is not None
             and gateway._search_defaults is not None)

    def journal_row(identifier):
        with sqlite3.connect(path) as database:
            database.row_factory = sqlite3.Row
            return database.execute('SELECT * FROM tasks WHERE id=?', (identifier,)).fetchone()

    def on_gateway(function, *args):
        future = gateway_executor.create_task(function, *args)
        wait(future.done)
        return future.result()

    peers.journal_row = journal_row
    peers.on_gateway = on_gateway
    yield peers, start, status, stop, restart
    peers.finish = True
    stop_gateway()
    executor.shutdown(timeout_sec=5)
    thread.join(timeout=5)
    for node in (gateway, client, peers, guard):
        node.destroy_node()
    context.try_shutdown()
    with sqlite3.connect(path) as database:
        print('task fixture states:', database.execute(
            'SELECT state,pause_requested,navigation_stopped,cancel_requested,remaining_sec FROM tasks').fetchall())
        print('task fixture transitions:', [(at, json.loads(data).get('state')) for at, data in database.execute(
            "SELECT at,data FROM events WHERE kind='state' ORDER BY seq")])


def test_admission_deduplicates_and_rejects_conflicting_payload(system):
    peers, start, status, stop, _ = system
    assert start().ok
    wait(lambda: status()['state'] == 'running')
    assert start().ok
    assert not start(parameters='{"revisit_known":true}').ok
    assert not start(identifier='task-2').ok
    assert len(peers.received) == 1
    assert stop()['task']['state'] == 'canceling'
    wait(lambda: status()['state'] == 'canceled')
    assert start().data['task']['state'] == 'canceled'
    assert len(peers.received) == 1


def test_pause_is_observable_and_does_not_finish_task(system):
    peers, start, status, stop, _ = system
    assert start().ok
    peers.paused = True
    wait(lambda: status()['state'] == 'paused')
    assert 'StopZone' in status()['detail']
    assert status()['result']['reason_code'] == 'executor_paused'
    peers.paused = False
    wait(lambda: status()['state'] == 'running')
    assert 'reason_code' not in status()['result']
    stop('')
    wait(lambda: status()['state'] == 'canceled')
    assert status()['result']['reason_code'] == 'canceled'


@pytest.mark.parametrize('capability', ['navigate', 'explore', 'search'])
@pytest.mark.parametrize('abort', [False, True])
def test_terminal_state_comes_from_ros_result(system, capability, abort):
    peers, start, status, _, _ = system
    peers.abort = abort
    parameters = {'navigate': '{"x":0,"y":0}', 'explore': '{}', 'search': '{"query":"any label"}'}[capability]
    wait(lambda: peers.gateway._action_clients[capability].server_is_ready())
    assert start(capability, parameters).ok
    wait(lambda: len(peers.received) == 1)
    peers.finish = True
    wait(lambda: status()['state'] in ('succeeded', 'failed'))
    assert status()['state'] == ('failed' if abort else 'succeeded')
    # The stable reason beside the text: the executor's own outcome where it declares one.
    assert status()['result']['reason_code'] == {
        'navigate': ('succeeded', 'executor_aborted'), 'explore': ('succeeded', 'incomplete'),
        'search': ('found', 'budget_exhausted')}[capability][abort]
    stages = peers.gateway._budget.summary()['stages']
    assert stages['queue']['count'] == stages['execution']['count'] == 1
    assert 0 <= stages['queue']['p50_sec'] <= stages['queue']['p99_sec'] < 30


@pytest.mark.parametrize('capability,parameters', [('explore', '{}'), ('search', '{"query":"cup"}')])
def test_an_aborted_parent_keeps_resources_when_native_navigation_has_not_stopped(system, capability, parameters):
    peers, start, status, stop, _ = system
    peers.abort = peers.finish = True
    peers.navigation_stopped = False
    wait(lambda: peers.gateway._action_clients[capability].server_is_ready())
    assert start(capability, parameters).ok
    wait(lambda: status()['state'] == 'unknown')
    task = status()
    assert task['stop'] == 'uncertain' and task['holding_resources']
    assert task['result']['navigation_stopped'] is False and task['reason_code'] == 'navigation_stop_unconfirmed'
    assert stop()['stop'] == 'uncertain'
    assert start('navigate', '{"x":0,"y":0}', 'blocked').error == 'execution_uncertain'


def test_restart_recovers_live_exploration_without_resubmitting(system):
    peers, start, status, stop, restart = system
    assert start().ok
    wait(lambda: status()['state'] == 'running')
    restart()
    assert start().ok
    assert len(peers.received) == 1
    stop()
    wait(lambda: status()['state'] == 'canceled')
    restart()
    assert status()['state'] == 'canceled'


def test_late_acceptance_still_gets_canceled(system):
    peers, start, status, stop, _ = system
    peers.acceptance_delay = 0.4
    assert start().ok
    time.sleep(0.25)
    assert stop()['accepted']
    wait(lambda: status()['state'] == 'canceled')
    assert len(peers.received) <= 1


def test_restart_does_not_revive_navigation_lease(system):
    peers, start, status, _, restart = system
    assert start('navigate', '{"x":0,"y":0}').ok
    wait(lambda: status()['state'] == 'running')
    restart()
    wait(lambda: status()['state'] == 'canceled')
    assert len(peers.received) == 1


def test_other_ros_clients_keep_their_ownership(system):
    from rclpy.action import ActionClient
    peers, start, status, stop, _ = system
    native = ActionClient(peers, Explore, '/robot/explore')
    wait(native.server_is_ready)
    accepted = native.send_goal_async(Explore.Goal())
    wait(accepted.done)
    handle = accepted.result()
    assert handle.accepted
    wait(lambda: len(peers.received) == 1)
    wait(lambda: bool(peers.gateway._observed['explore']))
    assert not start().ok
    assert not stop('')
    result = handle.get_result_async()
    handle.cancel_goal_async()
    wait(result.done)
    assert status() is None
    native.destroy()


def test_duplicate_gateway_cannot_own_the_same_journal(tmp_path):
    context = Context()
    rclpy.init(context=context)
    parameter = Parameter('database_path', value=str(tmp_path / 'tasks.sqlite3'))
    gateway = TaskGateway(context=context, parameter_overrides=[parameter])
    try:
        with pytest.raises(BlockingIOError):
            TaskGateway(context=context, parameter_overrides=[parameter], namespace='/duplicate')
    finally:
        gateway.destroy_node()
        context.try_shutdown()


@pytest.mark.parametrize('completed_late', [False, True])
def test_lost_cancel_reply_is_retried_without_claiming_termination(completed_late):
    from queue import SimpleQueue
    from types import SimpleNamespace
    from unittest.mock import Mock
    from rclpy.task import Future

    old, retry = Future(), Future()
    if completed_late:
        old.set_result(SimpleNamespace(return_code=0))
    client = Mock()
    client.service_is_ready.return_value = True
    client.call_async.return_value = retry
    row = {'id': 'task-1', 'capability': 'explore', 'goal_id': bytes(16), 'cancel_requested': 1,
           'state': 'canceling', 'navigation_stopped': 0, 'result': '{}'}
    gateway = SimpleNamespace(
        _replies=SimpleQueue(), _active=lambda: [row], _row=lambda _: row, _recovering={'task-1'},
        _pending={('cancel', 'task-1'): old},
        _queried={('cancel', 'task-1'): time.monotonic() - 4},
        _terminal_seen={}, _cancel_clients={'explore': client},
        _reconcile=Mock(return_value=False), _unknown_results={}, _pausing=set(), _server_id=lambda _: 'server',
        _queue_reply=Mock(), _lookup_result=Mock(), _result=Mock(), _accepted=Mock(), _canceled=Mock(),
    )
    gateway._recover_base_scope = lambda task, now: TaskGateway._recover_base_scope(gateway, task, now)
    TaskGateway._tick(gateway)
    assert old.cancelled() == (not completed_late)
    client.remove_pending_request.assert_called_once_with(old)
    client.call_async.assert_called_once()
    assert gateway._pending[('cancel', 'task-1')] is retry
    TaskGateway._canceled(gateway, 'task-1', old)
    assert gateway._pending[('cancel', 'task-1')] is retry


def test_late_acceptance_error_cannot_replace_terminal_result():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from rclpy.task import Future

    future = Future()
    future.set_exception(RuntimeError('lost acceptance reply'))
    gateway = SimpleNamespace(_pending={}, _row=lambda _: {'state': 'succeeded'},
                              _update=Mock(), get_logger=Mock(), _pausing=set())
    TaskGateway._accepted(gateway, 'task-1', future)
    gateway._update.assert_not_called()


@pytest.mark.parametrize('cancel_before_restart,allow_navigation', [(False, True), (True, True), (False, False)])
def test_restart_handles_proven_unsent_task(system, cancel_before_restart, allow_navigation):
    peers, start, status, stop, restart = system
    # Hold the dispatch loop while service callbacks still admit and cancel work.
    for timer in peers.gateway.timers:
        timer.cancel()
    assert start('navigate', '{"x":0,"y":0}').ok
    assert not peers.received
    if cancel_before_restart:
        assert stop()['accepted']
    restart(allow_navigation=allow_navigation)
    if not allow_navigation:
        wait(lambda: status()['state'] == 'failed')
        assert not peers.received
    elif cancel_before_restart:
        wait(lambda: status()['state'] == 'canceled')
        assert not peers.received
    else:
        wait(lambda: status()['state'] == 'running')
        assert len(peers.received) == 1
        stop()
        wait(lambda: status()['state'] == 'canceled')


def test_failed_submission_is_durable_and_never_replayed(tmp_path):
    from types import SimpleNamespace
    from unittest.mock import Mock

    from lekiwi_rmf.latency_budget import LatencyBudget
    from lekiwi_rmf.task_journal import TaskJournal

    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'explore', '{}', bytes(16))
        action = Mock()
        action.server_is_ready.return_value = True
        action.send_goal_async.side_effect = RuntimeError('transport lost')
        gateway = SimpleNamespace(_journal=journal, _enabled={'explore': True}, _observed={'explore': set()},
                                  _action_clients={'explore': action}, _children=Mock(busy=lambda: False), _sent=set(),
                                  _started={}, _recovering=set(), _update=journal.update,
                                  _server_id=lambda _: 'server', get_logger=Mock(),
                                  _budget=LatencyBudget('task'), _admitted_at={}, _dispatched_at={})
        gateway._delivery_failed = lambda task, error: TaskGateway._delivery_failed(gateway, task, error)
        TaskGateway._dispatch(gateway, journal.row('task'), time.monotonic())
        assert journal.row('task')['dispatched']
        assert journal.row('task')['state'] == 'unknown'
        assert gateway._recovering == {'task'}
    finally:
        journal.close()


def test_dispatch_waits_for_observed_foreign_goal(tmp_path):
    from types import SimpleNamespace
    from unittest.mock import Mock

    from lekiwi_rmf.task_journal import TaskJournal

    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'explore', '{}', bytes(16))
        action = Mock()
        gateway = SimpleNamespace(_journal=journal, _enabled={'explore': True}, _observed={'navigate': {bytes(range(16))}},
                                  _action_clients={'explore': action})
        TaskGateway._dispatch(gateway, journal.row('task'), time.monotonic())
        assert not journal.row('task')['dispatched']
        action.send_goal_async.assert_not_called()
    finally:
        journal.close()


def test_user_cancel_preserves_navigation_deadline_failure(tmp_path):
    from types import SimpleNamespace
    from rclpy.task import Future
    from action_msgs.msg import GoalStatus

    from lekiwi_rmf.task_journal import TaskJournal

    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'navigate', '{}', bytes(16))
        journal.request_cancel('task', reason=2)
        gateway = SimpleNamespace(_journal=journal, _active=journal.active,
                                  _row=journal.row, _update=journal.update, _pending={}, _pausing=set(),
                                  _recovering=set(), _live={})
        gateway._task_row = lambda values: TaskGateway._task_row(gateway, values)
        gateway._effects = lambda capability, values: TaskGateway._effects(gateway, capability, values)
        gateway._view = lambda row: TaskGateway._view(gateway, row)
        response = TaskGateway._api_cancel(gateway, {'task_id': 'task'})
        assert response['accepted'] and response['receipt']['reason'] == 'deadline'
        future = Future()
        future.set_result(NavigateToPose.Impl.GetResultService.Response(
            status=GoalStatus.STATUS_CANCELED, result=NavigateToPose.Result()))
        TaskGateway._result(gateway, 'task', future)
        assert journal.row('task')['state'] == 'failed'
        assert 'navigation deadline reached' in journal.row('task')['detail']
    finally:
        journal.close()


def test_invalid_native_result_does_not_crash_gateway(tmp_path):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from rclpy.task import Future
    from action_msgs.msg import GoalStatus

    from lekiwi_rmf.task_journal import TaskJournal

    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'explore', '{}', bytes(16))
        gateway = SimpleNamespace(_row=journal.row, _update=journal.update,
                                  _pending={}, get_logger=Mock(), _pausing=set())
        future = Future()
        future.set_result(Explore.Impl.GetResultService.Response(
            status=GoalStatus.STATUS_SUCCEEDED,
            result=Explore.Result(complete=True, mapped_area_m2=float('nan'))))
        TaskGateway._result(gateway, 'task', future)
        assert journal.row('task')['state'] == 'unknown'
        assert journal.row('task')['result'] == '{"reason_code": "result_unconfirmed"}'
    finally:
        journal.close()


def test_canceled_acceptance_request_records_uncertain_delivery():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from rclpy.task import Future

    future = Future()
    future.cancel()
    gateway = SimpleNamespace(_pending={}, _recovering=set(),
                              _row=lambda _: {'state': 'starting'}, _update=Mock(), get_logger=Mock())
    gateway._delivery_failed = lambda task, error: TaskGateway._delivery_failed(gateway, task, error)
    TaskGateway._accepted(gateway, 'task', future)
    assert gateway._recovering == {'task'}
    gateway._update.assert_called_once_with('task', 'unknown', 'action acceptance unconfirmed; not resubmitted',
                                            code='acceptance_unconfirmed')


def test_terminal_task_releases_lost_transport_requests(tmp_path):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from rclpy.task import Future

    from lekiwi_rmf.latency_budget import LatencyBudget
    from lekiwi_rmf.task_journal import TaskJournal

    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'explore', '{}', bytes(16))
        futures = {kind: Future() for kind in ('send', 'result', 'cancel', 'stop')}
        result_client, cancel_client, stop_client = Mock(), Mock(), Mock()
        gateway = SimpleNamespace(
            _journal=journal, _row=journal.row, _events=Mock(),
            _pending={(kind, 'task'): future for kind, future in futures.items()},
            _queried={(kind, 'task'): 0 for kind in futures},
            _result_clients={'explore': result_client}, _cancel_clients={'explore': cancel_client},
            _stop_clients={'explore': stop_client},
            _recovering={'task'}, _sent={'task'}, _started={'task': 0}, _terminal_seen={'task': 0}, _base_stop_since={},
            _pausing=set(), _pause_started={}, _unknown_results={}, _unknown_cancels={}, _unknown_since={},
            _budget=LatencyBudget('task'), _admitted_at={}, _dispatched_at={'task': 0.})
        gateway._release_requests = lambda task, row: TaskGateway._release_requests(gateway, task, row)
        TaskGateway._update(gateway, 'task', 'succeeded', 'finished', {'complete': True})
        assert journal.row('task')['state'] == 'succeeded'
        assert not gateway._pending and not gateway._queried
        assert all(future.cancelled() for future in futures.values())
        result_client.remove_pending_request.assert_called_once_with(futures['result'])
        cancel_client.remove_pending_request.assert_called_once_with(futures['cancel'])
        stop_client.remove_pending_request.assert_called_once_with(futures['stop'])
        assert not gateway._recovering and not gateway._sent
    finally:
        journal.close()


def test_late_result_reply_preserves_current_lookup(tmp_path):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from rclpy.task import Future
    from action_msgs.msg import GoalStatus

    from lekiwi_rmf.task_journal import TaskJournal

    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'explore', '{}', bytes(16))
        old, current = Future(), Future()
        gateway = SimpleNamespace(_row=journal.row, _update=journal.update,
                                  _pending={('result', 'task'): current}, _recovering=set(), get_logger=Mock())
        old.set_result(Explore.Impl.GetResultService.Response(status=GoalStatus.STATUS_UNKNOWN))
        TaskGateway._result(gateway, 'task', old)
        assert gateway._pending[('result', 'task')] is current
        current.set_result(Explore.Impl.GetResultService.Response(
            status=GoalStatus.STATUS_SUCCEEDED, result=Explore.Result(complete=True, navigation_stopped=True)))
        TaskGateway._result(gateway, 'task', current)
        assert journal.row('task')['state'] == 'succeeded'
        assert not gateway._pending
    finally:
        journal.close()


@pytest.mark.parametrize('finished,stopped,native_state,expected', [
    (False, True, '', 'unknown'), (True, False, '', 'unknown'),
    (True, True, '', 'failed'), (True, True, 'succeeded', 'succeeded'),
])
def test_late_stop_receipt_separates_stop_and_outcome(tmp_path, finished, stopped, native_state, expected):
    from lekiwi_rmf.srv import GetExecutionStop
    from lekiwi_rmf.task_journal import TaskJournal

    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        goal_id = bytes(range(16))
        journal.admit('task', 'explore', '{}', goal_id)
        journal.mark_dispatched('task', 'original')
        journal.update('task', 'unknown', 'result lost', code='result_unconfirmed')
        future = Future()
        future.set_result(GetExecutionStop.Response(
            finished=finished, navigation_stopped=stopped, native_state=native_state,
            result_json='{"complete":true,"mapped_area_m2":2.5}' if native_state else ''))
        gateway = SimpleNamespace(_row=journal.row, _pending={('stop', 'task'): future}, _update=journal.update)
        gateway._finish_stop_receipt = lambda row, result: TaskGateway._finish_stop_receipt(gateway, row, result)
        TaskGateway._received_stop(gateway, 'task', future, 'original')
        row = journal.row('task')
        assert row['state'] == expected
        result = json.loads(row['result'])
        if expected in ('failed', 'succeeded'):
            assert result['navigation_stopped'] is True
            assert result['stop_receipt'] == {'goal_id': goal_id.hex(), 'executor_id': 'original'}
        if native_state:
            assert result['mapped_area_m2'] == 2.5
        elif expected == 'failed':
            assert result['outcome_known'] is False
    finally:
        journal.close()


def test_stop_receipt_survives_executor_restart_for_the_exact_identity(tmp_path, monkeypatch):
    from lekiwi_rmf.execution_stop import ExecutionStops
    from lekiwi_rmf.srv import GetExecutionStop

    monkeypatch.setattr('lekiwi_rmf.execution_stop.Path.home', lambda: tmp_path)
    monkeypatch.setattr('lekiwi_rmf.execution_stop.server_instance', lambda *_: 'original')
    node = SimpleNamespace(create_service=lambda *_, **__: None)
    goal_id = bytes(range(16))
    writer = ExecutionStops(node, '/robot/explore', None)
    writer.record(goal_id, finished=True, native_state='succeeded',
                  result=Explore.Result(complete=True, mapped_area_m2=2.5, navigation_stopped=True),
                  navigation_stopped=True)
    monkeypatch.setattr('lekiwi_rmf.execution_stop.server_instance', lambda *_: 'replacement')
    reader = ExecutionStops(node, '/robot/explore', None)
    original = GetExecutionStop.Request(goal_id=list(goal_id), executor_id='original')
    proof = reader._read(original, GetExecutionStop.Response())
    assert proof.finished and proof.navigation_stopped and proof.native_state == 'succeeded'
    assert json.loads(proof.result_json)['mapped_area_m2'] == 2.5
    original.executor_id = 'replacement'
    assert not reader._read(original, GetExecutionStop.Response()).finished


@pytest.mark.parametrize('exact,stopped,expected', [(False, True, 'unknown'),
                                                    (True, False, 'unknown'),
                                                    (True, True, 'canceled')])
def test_movegroup_requires_the_exact_sealed_controller_scope(tmp_path, exact, stopped, expected):
    from lekiwi_rmf.srv import GetExecutionStop
    from lekiwi_rmf.task_journal import TaskJournal

    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        parent = bytes(range(16))
        journal.admit('task', 'reach', '{}', parent)
        journal.mark_dispatched('task', 'move-group')
        journal.update('task', 'unknown', 'scope stop unconfirmed',
                       {'native_state': 'canceled', 'arm_parent_terminal': True}, 'arm_stop_unconfirmed')
        future = Future()
        future.set_result(GetExecutionStop.Response(finished=True, arm_stopped=stopped))
        gateway = SimpleNamespace(_row=journal.row, _pending={('arm_stop', 'task'): future}, _update=journal.update)
        gateway._finish_stop_receipt = lambda row, result: TaskGateway._finish_stop_receipt(gateway, row, result)
        scope = parent.hex() if exact else bytes(16).hex()
        TaskGateway._received_arm_stop(gateway, 'task', future, scope)
        assert journal.row('task')['state'] == expected
    finally:
        journal.close()


@pytest.mark.parametrize('fault', ['collision', 'permission'])
def test_navigation_pause_waits_for_terminal_proof_then_resumes_same_destination(system, fault):
    peers, start, status, stop, _ = system
    peers.hold_cancel = True
    assert start('navigate', '{"x":1,"y":2,"yaw":0.5}').ok
    wait(lambda: len(peers.received) == 1 and status()['state'] == 'running')
    original = peers.received[0]
    old_row = peers.journal_row('task-1')
    if fault == 'collision':
        peers.collision_stop = True
    else:
        peers.permission = False
    wait(lambda: peers.journal_row('task-1')['state'] == 'paused')
    assert json.loads(peers.journal_row('task-1')['result'])['reason_code'] == (
        'collision_stop' if fault == 'collision' else 'base_motion_denied')
    budget = peers.journal_row('task-1')['remaining_sec']
    time.sleep(1.2)
    assert peers.journal_row('task-1')['remaining_sec'] == budget
    assert peers.received == [original]
    peers.collision_stop, peers.permission = False, True
    time.sleep(1.2)
    assert peers.received == [original]  # Clear inputs alone cannot authorize a second attempt.
    peers.hold_cancel = False
    wait(lambda: len(peers.received) == 2)
    assert peers.received[1] != original
    from rclpy.task import Future
    from action_msgs.msg import GoalStatus
    late = Future()
    late.set_result(NavigateToPose.Impl.GetResultService.Response(status=GoalStatus.STATUS_SUCCEEDED))
    peers.gateway._queue_reply('result', old_row, late)
    time.sleep(0.3)
    assert status()['state'] == 'running'
    assert peers.journal_row('task-1')['parameters'] == '{"x": 1, "y": 2, "yaw": 0.5}'
    assert stop()['accepted']
    wait(lambda: status()['state'] == 'canceled')


@pytest.mark.parametrize('cancel', [False, True])
def test_cancel_and_restart_while_navigation_is_safely_paused(system, cancel):
    peers, start, status, stop, restart = system
    assert start('navigate', '{"x":1,"y":2}').ok
    wait(lambda: len(peers.received) == 1 and status()['state'] == 'running')
    peers.collision_stop = True
    wait(lambda: peers.journal_row('task-1')['navigation_stopped'])
    restart()
    time.sleep(0.3)
    assert len(peers.received) == 1
    if cancel:
        assert stop()['accepted']
        wait(lambda: status()['state'] == 'canceled')
        peers.collision_stop = False
        time.sleep(1.2)
        assert len(peers.received) == 1
    else:
        peers.collision_stop = False
        wait(lambda: len(peers.received) == 2)
        stop()
        wait(lambda: status()['state'] == 'canceled')


@pytest.mark.parametrize('capability,child_active,startup_pause', [
    ('explore', False, False), ('navigate', False, False),
    ('navigate', True, False), ('navigate', True, True)])
def test_replacement_server_reconciles_forgotten_task_without_replay(system, capability, child_active, startup_pause):
    peers, start, status, _, _ = system
    gateway = peers.gateway
    if startup_pause:
        execute = peers.execute

        def pause_first_goal(goal, result, feedback):
            if not peers.received:
                peers.permission = False
            return execute(goal, result, feedback)

        peers.execute = pause_first_goal
    assert start(capability, '{"x":1,"y":2}' if capability == 'navigate' else '{}').ok
    if startup_pause:
        wait(lambda: peers.journal_row('task-1')['navigation_stopped'])
        peers.permission = True
    wait(lambda: status()['state'] == 'running' and peers.journal_row('task-1')['goal_id'] in peers.received)
    received = list(peers.received)
    assert not startup_pause or len(received) >= 2
    running_goal = peers.journal_row('task-1')['goal_id']
    lookup = gateway._lookup_result

    def lose_results():
        # Lose transport after admission, including the already pending result.
        gateway._lookup_result = lambda _: None
        pending = gateway._pending.pop(('result', 'task-1'), None)
        if pending is not None:
            gateway._result_clients[capability].remove_pending_request(pending)
            pending.cancel()

    peers.on_gateway(lose_results)
    if capability == 'navigate':
        wait(lambda: bool(peers.guard._active))
        peers.guard._status = lambda *_: None  # Lose terminal status, as with a crashed Nav2 server.
    server_id = peers.journal_row('task-1')['server_id']
    assert server_id
    child = None
    if child_active:
        from action_msgs.msg import GoalStatus, GoalStatusArray
        child = peers.create_publisher(GoalStatusArray, '/follow_path/_action/status',
                                       QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        child.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
        wait(gateway._children.busy)
    peers.finish = True
    wait(lambda: running_goal in peers.completed)
    server = 'navigation' if capability == 'navigate' else 'exploration'
    getattr(peers, server).destroy()
    setattr(peers, server, ActionServer(
        peers, NavigateToPose if capability == 'navigate' else Explore,
        '/navigate_to_pose' if capability == 'navigate' else '/robot/explore',
        peers.navigate if capability == 'navigate' else peers.explore, goal_callback=peers.accept,
        cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup()))
    wait(lambda: gateway._server_id(capability) not in ('', server_id))
    gateway._recovering.add('task-1')
    gateway._lookup_result = lookup
    if capability == 'explore':
        wait(lambda: status()['state'] == 'unknown')
        time.sleep(3.5)
        assert status()['state'] == 'unknown' and status()['holding_resources']
        assert peers.received == received and not start(identifier='blocked').ok
        return
    if child_active:
        wait(lambda: status()['state'] == 'unknown')
        time.sleep(3.5)
        assert status()['state'] == 'unknown'
        assert not start(identifier='blocked').ok
        child.publish(GoalStatusArray())
    wait(lambda: status()['state'] == 'failed', timeout=10)
    task = status()
    result = task['result']
    assert result['outcome_known'] is False
    assert result['termination_confirmed'] is True
    assert task['parameters'] == ({'x': 1, 'y': 2} if capability == 'navigate' else {})
    assert peers.received == received
    assert start(identifier='task-2').ok


@pytest.mark.parametrize('original,current,guard,foreign,capability,sent,expected', [
    ('old', 'new', True, False, 'explore', True, False), ('old', 'new', True, False, 'navigate', True, True),
    ('', 'new', True, False, 'explore', False, False), ('old', 'new', False, False, 'explore', True, False),
    ('old', 'new', True, True, 'explore', True, False),
    # An absent goal does not prove that MoveGroup stopped its controller child.
    ('same', 'same', True, False, 'reach', False, False), ('same', 'same', True, False, 'skill', False, False),
    ('same', 'same', True, False, 'explore', False, False), ('old', 'new', True, False, 'search', True, False),
    ('old', 'new', True, False, 'skill', True, False),
    ('same', 'same', True, False, 'explore', True, False), ('same', 'same', True, False, 'navigate', False, False),
    ('same', 'same', False, False, 'explore', False, False), ('same', 'same', True, True, 'explore', False, False),
])
@pytest.mark.parametrize('deadline', [False, True])
def test_reconciliation_requires_a_server_that_denies_the_goal_and_clear_owner_guard(
        original, current, guard, foreign, capability, sent, expected, deadline):
    from types import SimpleNamespace
    from unittest.mock import Mock
    row = {'id': 'task', 'capability': capability, 'server_id': original, 'goal_id': bytes(16),
           'cancel_requested': 2 if deadline else 0, 'result': '{}'}
    recovering_base = capability in ('explore', 'search') and bool(original) and original != current
    recovering_skill = capability == 'skill' and bool(original) and original != current
    gateway = SimpleNamespace(
        _unknown_results={'task': current}, _unknown_cancels={'task': current}, _unknown_since={'task': 5.0},
        _sent={'task'} if sent else set(),
        _server_id=lambda _: current, _observed={capability: {bytes(range(16))} if foreign else set()},
        _guard=(guard, 10.0), _children=Mock(busy=lambda: False), _update=Mock(),
        _recover_base_scope=lambda *_: False, _row=lambda _: row, _publish_resources=lambda: None)
    assert TaskGateway._reconcile(gateway, row, 10.1) == expected
    assert gateway._update.called == (expected or recovering_base or recovering_skill)
    if expected and deadline:
        assert gateway._update.call_args.args[2].startswith('navigation deadline reached;')
    if capability in ('explore', 'search'):
        gateway._update.reset_mock()
        assert not TaskGateway._reconcile(gateway, {**row, 'result': '{"navigation_stopped": false}'}, 10.1)
        assert gateway._update.called == recovering_base


def test_navigation_pause_with_unconfirmed_stop_expires_owner_lease(system):
    peers, start, status, _, _ = system
    peers.hold_cancel = True
    assert start('navigate', '{"x":1,"y":2}').ok
    wait(lambda: len(peers.received) == 1 and status()['state'] == 'running')
    peers.collision_stop = True
    wait(lambda: 'task-1' in peers.gateway._pausing)
    peers.gateway._pause_started['task-1'] -= 4.0
    wait(lambda: status()['state'] == 'unknown')
    assert 'task-1' in peers.gateway._recovering
    assert len(peers.received) == 1
    peers.hold_cancel = False
    wait(lambda: peers.journal_row('task-1')['navigation_stopped'])
    assert status()['state'] == 'paused'


def test_navigation_active_budget_reaches_deadline(system):
    peers, start, status, _, _ = system
    assert start('navigate', '{"x":1,"y":2}').ok
    wait(lambda: len(peers.received) == 1 and status()['state'] == 'running')
    peers.on_gateway(peers.gateway._journal.navigation_budget, 'task-1', 0.01)
    wait(lambda: status()['state'] == 'failed')
    assert 'navigation deadline reached' in status()['detail']
    assert status()['result']['reason_code'] == 'budget_exhausted'
    assert len(peers.received) == 1


def test_owner_guard_terminal_cleanup_releases_pending_requests():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from rclpy.task import Future
    goal = bytes(16)
    cancel, result = Future(), Future()
    guard = SimpleNamespace(_active={goal}, _seen={goal: 1}, _instances={goal: 'old'},
                            _forgotten={goal: ('new', 1)}, _cancels={goal: (cancel, 1)},
                            _results={goal: (result, 1)}, _cancel=Mock(), _result=Mock())
    ExplorationOwnerGuard._finished(guard, goal)
    assert not guard._active and not guard._instances and not guard._forgotten
    assert not guard._cancels and not guard._results
    assert cancel.cancelled() and result.cancelled()
    guard._cancel.remove_pending_request.assert_called_once_with(cancel)
    guard._result.remove_pending_request.assert_called_once_with(result)


def test_owner_guard_recovers_terminal_proof_when_status_was_lost(system):
    peers, start, status, _, _ = system
    assert start('navigate', '{"x":1,"y":2}').ok
    wait(lambda: peers.guard._active and status()['state'] == 'running')
    peers.guard._status = lambda *_: None
    peers.finish = True
    wait(lambda: status()['state'] == 'succeeded')
    wait(lambda: not peers.guard._active)
    assert len(peers.received) == 1


def test_unknown_native_result_stops_lease_without_a_server_identity(tmp_path):
    from types import SimpleNamespace
    from rclpy.task import Future
    from action_msgs.msg import GoalStatus
    from lekiwi_rmf.task_journal import TaskJournal
    journal = TaskJournal(tmp_path / 'tasks.db')
    try:
        journal.admit('task', 'navigate', '{"x":1,"y":2}', bytes(16))
        journal.mark_dispatched('task')
        gateway = SimpleNamespace(_row=journal.row, _update=journal.update, _pending={}, _recovering=set())
        future = Future()
        future.set_result(NavigateToPose.Impl.GetResultService.Response(status=GoalStatus.STATUS_UNKNOWN))
        TaskGateway._result(gateway, 'task', future)
        assert gateway._recovering == {'task'}
        assert journal.row('task')['state'] == 'unknown'
    finally:
        journal.close()


@pytest.mark.parametrize('stop_unconfirmed', [False, True])
def test_restart_during_navigation_pause_preserves_intent_until_terminal_proof(system, stop_unconfirmed):
    peers, start, status, stop, restart = system
    peers.hold_cancel = True
    assert start('navigate', '{"x":1,"y":2}').ok
    wait(lambda: len(peers.received) == 1 and status()['state'] == 'running')
    peers.collision_stop = True
    wait(lambda: peers.journal_row('task-1')['state'] == 'paused')
    budget = peers.journal_row('task-1')['remaining_sec']
    if stop_unconfirmed:
        peers.gateway._pause_started['task-1'] -= 4.0
        wait(lambda: status()['state'] == 'unknown')
    restart()
    peers.collision_stop = False
    time.sleep(1.2)
    assert len(peers.received) == 1
    assert peers.journal_row('task-1')['remaining_sec'] == budget
    peers.hold_cancel = False
    wait(lambda: len(peers.received) == 2)
    assert stop()['accepted']
    wait(lambda: status()['state'] == 'canceled')


def test_exploration_defaults_are_valid_without_any_parameters():
    goal = task_goal('explore', {})
    assert goal.revisit_known is False
    assert goal.max_duration_sec == goal.max_radius_m == 0.0
    assert goal.resume_task_id == ''
    # No region: a zero radius is the action's "not set".
    assert goal.region_radius_m == 0.0


def test_exploration_goal_carries_its_region():
    goal = task_goal('explore', {'region': {'x': 1, 'y': -2, 'radius_m': 1.5}, 'max_radius_m': 4})
    assert (goal.region_x, goal.region_y, goal.region_radius_m, goal.max_radius_m) == (1.0, -2.0, 1.5, 4.0)


def test_capability_defaults_and_task_metadata_come_from_explorer(system):
    peers, start, status, _, restart = system
    gateway = peers.gateway
    catalog = json.loads(gateway._capabilities(None, Trigger.Response()).message)
    explore = next(item for item in catalog['capabilities'] if item['name'] == 'explore')
    assert explore['required_parameters'] == []
    assert explore['defaults'] == {'revisit_known': False, 'max_duration_sec': 0.0,
                                   'max_radius_m': 0.0, 'region': None, 'resume_task_id': ''}
    assert explore['effective_defaults']['region'] is None and explore['frame'] == 'map'
    assert explore['schema']['properties']['region']['properties']['radius_m']['max'] == 3.0
    assert explore['effective_defaults']['max_duration_sec'] == 60.0
    assert explore['effective_defaults']['max_radius_m'] == 3.0
    assert catalog['terminal_states'] == ['canceled', 'failed', 'succeeded']
    assert start(parameters='{"max_radius_m":2,"revisit_known":true}').ok
    wait(lambda: status()['state'] == 'running')
    task = status()
    metadata = {name: task[name] for name in ('parameters', 'effective_parameters')}
    assert metadata['effective_parameters'] == {
        'max_duration_sec': 60.0, 'max_radius_m': 2,
        'revisit_known': True, 'resume_task_id': ''}
    restart()
    task = status()
    assert {name: task[name] for name in metadata} == metadata
    peers.finish = True
    wait(lambda: status()['state'] == 'succeeded')
    task = status()
    assert task['result']['complete'] is True
    assert {name: task[name] for name in metadata} == metadata


def test_missing_explorer_defaults_block_submission(system):
    peers, start, status, _, _ = system
    peers.explore_defaults.publish(String(data='{}'))
    wait(lambda: peers.gateway._exploration_defaults is None)
    catalog = json.loads(peers.gateway._capabilities(None, Trigger.Response()).message)
    assert catalog['observations']['services']['query'] == '/robot/observations/query'
    assert not catalog['observations']['available']
    query = catalog['observations']['query']
    assert query['service'] == '/robot/perception/set_query' and query['type'] == 'lekiwi_rmf/srv/SetPerceptionQuery'
    assert not query['available'] and (query['max_labels'], query['max_label_chars']) == (16, 48)
    profile = catalog['observations']['proposal_profile']
    assert profile['service'] == '/robot/perception/apply_profile' and not profile['available']
    explore = next(item for item in catalog['capabilities'] if item['name'] == 'explore')
    assert explore['effective_defaults'] is None and not explore['available']
    reply = start()
    assert reply.error == 'capability_unavailable' and reply.data['next_condition'] == 'wait_capability_ready'
    assert status() is None


@pytest.mark.parametrize('text', ['invalid', '[]', '{}', '{"max_duration_sec":true,"max_radius_m":3}',
                                 '{"max_duration_sec":NaN,"max_radius_m":3}',
                                 '{"max_duration_sec":60,"max_radius_m":-1}',
                                 '[' * 1100 + '0' + ']' * 1100, ' ' * 4097,
                                 '{"max_duration_sec":' + '9' * 400 + ',"max_radius_m":3}'])
def test_invalid_explorer_defaults_are_not_advertised(system, text):
    peers, _, _, _, _ = system
    peers.explore_defaults.publish(String(data=text))
    wait(lambda: peers.gateway._exploration_defaults is None)


@pytest.mark.parametrize('parameters', ['{"max_duration_sec":61}', '{"max_radius_m":4}'])
def test_exploration_overrides_above_advertised_limits_are_rejected_before_admission(system, parameters):
    peers, start, status, _, _ = system
    response = start(parameters=parameters)
    assert not response.ok
    assert 'must be within [0, ' in response.detail
    assert status() is None
    assert not peers.received


def test_unsent_exploration_preserves_admitted_limits_after_restart(system):
    peers, start, status, _, restart = system
    for timer in peers.gateway.timers:
        timer.cancel()
    assert start().ok
    assert not peers.received
    peers.explore_defaults.publish(String(data='{"max_duration_sec":120,"max_radius_m":6}'))
    wait(lambda: peers.gateway._exploration_defaults['max_radius_m'] == 6)
    restart()
    wait(lambda: status()['state'] == 'running')
    assert len(peers.requests) == 1
    assert peers.requests[0].max_duration_sec == 60
    assert peers.requests[0].max_radius_m == 3
    assert start().ok  # Original omitted arguments still deduplicate.
    assert len(peers.requests) == 1


def test_navigation_deadline_is_enforced_locally_and_retries_keep_identity(system):
    peers, start, status, _, _ = system
    parameters = json.dumps({'x': 1., 'y': 0., 'deadline_unix_sec': time.time() + .5})
    assert start(capability='navigate', parameters=parameters).ok
    wait(lambda: status()['state'] in ('succeeded', 'canceled', 'failed'))
    assert status()['state'] == 'canceled'
    assert start(capability='navigate', parameters=parameters).ok


def test_travel_bound_requires_odometry_before_admission(system):
    _, start, _, _, _ = system
    response = start(capability='navigate', parameters='{"x":1,"y":0,"max_travel_m":1}')
    assert not response.ok and 'odometry' in response.detail


def test_search_goal_maps_query_region_and_budgets():
    deadline = time.time() + 60
    goal = task_goal('search', {'query': ' Any  Label ', 'region': {'x': 1, 'y': -2, 'radius_m': 1.5},
                                'max_duration_sec': 30, 'max_travel_m': 4, 'target_coverage': 0.8,
                                'deadline_unix_sec': deadline, 'camera_id': 'front', 'camera_sha256': 'e' * 64,
                                'map_id': 'a' * 64, 'map_epoch': 'b' * 32,
                                'recognizers': [['a' * 64, 'b' * 64], ['c' * 64, 'd' * 64]]})
    assert goal.query == ' Any  Label ' and (goal.region_x, goal.region_y, goal.region_radius_m) == (1.0, -2.0, 1.5)
    assert (goal.max_duration_sec, goal.max_travel_m, goal.target_coverage) == (30.0, 4.0, 0.8)
    assert (goal.deadline_unix_sec, goal.camera_id) == (deadline, 'front')
    assert (goal.map_id, goal.map_epoch) == ('a' * 64, 'b' * 32)
    assert goal.camera_sha256 == 'e' * 64
    assert list(goal.model_sha256s) == ['a' * 64, 'c' * 64] and list(goal.proposal_revisions) == ['b' * 64, 'd' * 64]
    default = task_goal('search', {'query': 'x'})
    assert default.region_radius_m == default.max_duration_sec == default.max_travel_m == default.target_coverage == 0.0
    assert default.deadline_unix_sec == 0.0 and default.camera_id == ''
    assert not default.model_sha256s and not default.proposal_revisions


def test_search_is_advertised_with_effective_limits_and_returns_coverage_evidence(system):
    peers, start, status, _, _ = system
    gateway = peers.gateway
    peers.search_defaults.publish(String(data='{}'))
    wait(lambda: gateway._search_defaults is None)
    catalog = json.loads(gateway._capabilities(None, Trigger.Response()).message)
    search = next(item for item in catalog['capabilities'] if item['name'] == 'search')
    assert search['required_parameters'] == ['query'] and search['effective_defaults'] is None
    assert search['parameters'] == ['query', 'deadline_unix_sec', 'camera_id', 'camera_sha256', 'recognizers',
                                    'map_id', 'map_epoch', 'region',
                                    'max_duration_sec', 'max_travel_m', 'target_coverage', 'minimum_score',
                                    'minimum_blue_fraction']
    assert not search['available']
    assert search['schema']['together'] == [['camera_id', 'camera_sha256', 'recognizers'], ['map_id', 'map_epoch']]
    assert start('search', '{"query":"cup"}').error == 'capability_unavailable'
    assert 'coverage_reached' in search['outcomes'] and search['labels'] == '/robot/perception/profile'
    peers.search_defaults.publish(String(data='{"max_duration_sec":60.0,"max_travel_m":20.0,"target_coverage":0.9}'))
    wait(lambda: gateway._search_defaults is not None)
    wait(lambda: gateway._action_clients['search'].server_is_ready())
    catalog = json.loads(gateway._capabilities(None, Trigger.Response()).message)
    search = next(item for item in catalog['capabilities'] if item['name'] == 'search')
    assert search['available'] and search['effective_defaults'] == {
        'max_duration_sec': 60.0, 'max_travel_m': 20.0, 'target_coverage': 0.9, 'region': None}
    rejected = start('search', '{"query":"any label","max_travel_m":21}', 'too-far')
    assert not rejected.ok and 'max_travel_m must be within [0, 20.0]' in rejected.detail
    assert start('search', '{"query":"any label","max_duration_sec":30,'
                 '"minimum_score":0.65,"minimum_blue_fraction":0.45}').ok
    wait(lambda: status()['state'] == 'running')
    assert status()['detail'].startswith('searching:')
    assert peers.requests[-1].query == 'any label'
    assert (peers.requests[-1].minimum_score, peers.requests[-1].minimum_blue_fraction) == (0.65, 0.45)
    assert (peers.requests[-1].max_duration_sec, peers.requests[-1].max_travel_m,
            peers.requests[-1].target_coverage) == (30.0, 20.0, 0.9)
    peers.finish = True
    wait(lambda: status()['state'] == 'succeeded')
    result = status()['result']
    assert result['outcome'] == 'found' and result['evidence_ids'] == ['e' * 64]
    assert result['coverage_fraction'] == 0.25 and json.loads(result['report_json'])


def test_disabled_search_profile_rejects_admission(tmp_path):
    context = Context()
    rclpy.init(context=context)
    gateway = TaskGateway(context=context, parameter_overrides=[
        Parameter('database_path', value=str(tmp_path / 'tasks.sqlite3')), Parameter('allow_search', value=False)])
    try:
        request = TaskApi.Request(schema=TASK_API_SCHEMA, request_json=json.dumps({
            'task_id': 's', 'capability': 'search', 'parameters': {'query': 'x'}, 'owner': 'test/disabled-search',
        }))
        response = gateway._api(gateway._api_submit)(request, TaskApi.Response())
        assert not response.ok and 'disabled' in response.detail
    finally:
        gateway.destroy_node()
        context.try_shutdown()


@pytest.mark.parametrize('text', ['invalid', '{}', '{"max_duration_sec":60,"max_travel_m":20}',
                                  '{"max_duration_sec":60,"max_travel_m":20,"target_coverage":1.5}',
                                  '{"max_duration_sec":60,"max_travel_m":-1,"target_coverage":0.9}',
                                  '{"max_duration_sec":true,"max_travel_m":20,"target_coverage":0.9}'])
def test_invalid_search_defaults_are_not_advertised(system, text):
    peers, _, _, _, _ = system
    peers.search_defaults.publish(String(data=text))
    wait(lambda: peers.gateway._search_defaults is None)


def test_capture_saves_a_fresh_frame_without_moving(system, tmp_path):
    peers, start, status, stop, _ = system
    peers.gateway._capture.directory = tmp_path / 'captures'
    image = Image()
    image.header.stamp = peers.get_clock().now().to_msg()
    image.header.frame_id = 'camera'
    image.height, image.width, image.encoding, image.step = 2, 2, 'rgb8', 6
    image.data = bytes([255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255])
    wait(lambda: peers.camera_pub.get_subscription_count() > 0)
    for _ in range(10):
        peers.camera_pub.publish(image)
        time.sleep(0.05)
    wait(lambda: peers.gateway._capture.fresh('front', 2) is not None)

    assert start(capability='capture', parameters='{}').ok
    wait(lambda: status()['state'] in ('succeeded', 'failed'))

    assert status()['state'] == 'succeeded'
    artifact = status()['result']
    assert Path(artifact['path']).is_file()
    assert len(artifact['sha256']) == 64
    assert artifact['camera'] == 'front'
    assert not peers.received, 'capture must not send a navigation goal'


@pytest.mark.parametrize('offset', [-60, 60])
def test_capture_refuses_newly_received_frames_with_invalid_source_age(system, tmp_path, offset):
    peers, start, _, _, _ = system
    peers.gateway._capture.directory = tmp_path / 'captures'
    image = Image()
    image.header.stamp = peers.get_clock().now().to_msg()
    image.header.stamp.sec += offset
    image.height, image.width, image.encoding, image.step = 1, 1, 'rgb8', 3
    image.data = bytes([255, 0, 0])
    wait(lambda: peers.camera_pub.get_subscription_count() > 0)
    peers.camera_pub.publish(image)
    wait(lambda: 'front' in peers.gateway._capture._frames)

    refusal = start(capability='capture', parameters='{"max_age_sec":2}')
    assert not refusal.ok and refusal.error == 'precondition_failed'
    assert not peers.gateway._capture.directory.exists()


class FakeRmf:
    def __init__(self):
        self.submits = []
        self.states = {}
        self.cancels = []
        self.answer = True
        self.booking = None
        self.accept_cancel = True

    def available(self):
        return True

    def submit(self, booking, waypoint, requester):
        self.booking = booking
        self.submits.append((waypoint, requester))
        if self.answer:
            self.states[booking] = 'running'
        return True

    def submission(self, booking):
        return self.answer if booking == self.booking else None

    def cancel(self, task):
        self.cancels.append((task, 'task_api'))
        reply = Future()
        reply.set_result(SimpleNamespace(success=self.accept_cancel))
        return reply

    def drop_cancel(self, future):
        future.cancel()

    def state(self, task, now):
        return self.states.get(task)

    def drop(self, task):
        self.states.pop(task, None)


def test_rmf_navigation_is_submitted_once_and_follows_the_summary(system):
    peers, start, status, _, _ = system
    rmf = FakeRmf()
    peers.on_gateway(setattr, peers.gateway, '_base_authority', 'rmf')
    peers.on_gateway(setattr, peers.gateway, '_rmf', rmf)

    # RMF owns the route, so a budget this gateway cannot measure is refused.
    bounded = start(capability='navigate', parameters='{"x":0.0,"y":0.0,"max_travel_m":5}')
    assert not bounded.ok and 'cannot be enforced' in bounded.detail

    assert start(capability='navigate', parameters='{"x":0.0,"y":0.0}').ok
    wait(lambda: status()['state'] == 'running')
    assert status()['effective_parameters']['waypoint'] == 'bench'
    time.sleep(0.6)
    assert rmf.submits == [('bench', 'test/robot-task-gateway')]

    rmf.states[rmf.booking] = 'succeeded'
    wait(lambda: status()['state'] == 'unknown')
    assert status()['holding_resources']
    peers.publish_stationary_odom = True
    wait(lambda: status()['state'] == 'succeeded')
    assert status()['effect']['source'] == 'rmf'
    assert not rmf.states.get(rmf.booking)


def test_rmf_cancel_retries_and_waits_for_terminal_proof_after_restart(system):
    peers, start, status, stop, restart = system
    rmf = FakeRmf()
    rmf.accept_cancel = False
    peers.on_gateway(setattr, peers.gateway, '_base_authority', 'rmf')
    peers.on_gateway(setattr, peers.gateway, '_rmf', rmf)
    assert start(capability='navigate', parameters='{"waypoint":"bench"}').ok
    wait(lambda: status()['state'] == 'running')
    assert stop()['stop'] == 'stopping'
    wait(lambda: len(rmf.cancels) >= 2)
    assert status()['state'] == 'canceling'
    assert status()['holding_resources']

    rmf.accept_cancel = True
    previous = len(rmf.cancels)
    restart(rmf=rmf)
    wait(lambda: len(rmf.cancels) > previous)
    assert status()['stop'] != 'confirmed'
    assert len(rmf.submits) == 1
    assert rmf.cancels[-1][0] == rmf.booking

    peers.publish_stationary_odom = True
    rmf.states[rmf.booking] = 'canceled'
    wait(lambda: status()['state'] == 'canceled')
    assert status()['stop'] == 'confirmed'
    assert not status()['holding_resources']


def test_rmf_missing_submit_reply_holds_resources_and_never_resubmits(system):
    peers, start, status, stop, restart = system
    rmf = FakeRmf()
    rmf.answer = None
    peers.on_gateway(setattr, peers.gateway, '_base_authority', 'rmf')
    peers.on_gateway(setattr, peers.gateway, '_rmf', rmf)
    assert start(capability='navigate', parameters='{"waypoint":"bench"}').ok
    wait(lambda: status()['state'] == 'unknown')
    restart(rmf=rmf)
    assert stop()['accepted']
    wait(lambda: bool(rmf.cancels))
    assert status()['holding_resources']
    assert len(rmf.submits) == 1 and rmf.cancels[0][0] == rmf.booking
    assert status()['stop'] != 'confirmed'


def test_rmf_late_submission_receipt_is_used_for_the_original_cancel(system):
    peers, start, status, stop, _ = system
    rmf = FakeRmf()
    rmf.answer = None
    peers.on_gateway(setattr, peers.gateway, '_base_authority', 'rmf')
    peers.on_gateway(setattr, peers.gateway, '_rmf', rmf)
    assert start('navigate', '{"waypoint":"bench"}').ok
    wait(lambda: status()['state'] == 'unknown')
    assert stop()['accepted']
    rmf.answer = True
    wait(lambda: bool(rmf.cancels))
    assert len(rmf.submits) == 1 and rmf.cancels[0][0] == rmf.booking
    assert status()['holding_resources']
    peers.publish_stationary_odom = True
    rmf.states[rmf.booking] = 'canceled'
    wait(lambda: status()['stop'] == 'confirmed')


@pytest.mark.parametrize('backend,server_id,code', [
    (None, '42', 'executor_owner_unknown'), (None, 'station-request-9', 'executor_owner_unknown'),
    (None, 'rmf:station-request-9', 'executor_owner_unknown'),
    ('nav2', 'rmf:station-request-9', 'executor_owner_unknown'),
    ('rmf', 'station-request-9', 'result_unconfirmed'),
])
def test_navigation_without_proven_executor_identity_never_uses_another_owner(system, backend, server_id, code):
    peers, start, status, stop, restart = system
    original = peers.gateway
    for timer in original.timers:
        timer.cancel()
    assert start('navigate', '{"x":0,"y":0}').ok
    row = peers.journal_row('task-1')
    metadata = json.loads(row['result'])
    if backend is None:
        metadata['_task'].pop('navigation_backend')
    else:
        metadata['_task']['navigation_backend'] = backend
    peers.on_gateway(original._journal.mark_dispatched, 'task-1', server_id)
    peers.on_gateway(original._journal.update, 'task-1', 'unknown', 'unidentified owner', metadata)
    rmf = FakeRmf()
    rmf.states['station-request-9'] = 'succeeded'
    restart(rmf=rmf)
    assert stop()['accepted']
    wait(lambda: status()['reason_code'] == code)
    assert status()['stop'] == 'uncertain' and status()['holding_resources']
    assert not rmf.submits and not rmf.cancels and not peers.received


@pytest.mark.parametrize('outcome,code', [('succeeded', 0), ('failed', 1), ('uncertain', 2), ('canceled', 130)])
def test_explore_cli_uses_registered_task_identity_and_gateway_stop(system, outcome, code):
    from lekiwi_rmf.explore_client import ExploreClient

    peers, _, status, _, _ = system
    interrupted = threading.Event()
    result = []
    peers.abort = outcome in ('failed', 'uncertain')
    peers.navigation_stopped = outcome != 'uncertain'
    node = ExploreClient(context=peers.context)
    worker = threading.Thread(target=lambda: result.append(node.run(interrupted, task_id='attended')), daemon=True)
    worker.start()
    try:
        wait(lambda: len(peers.received) == 1)
        if outcome == 'canceled':
            interrupted.set()
        else:
            peers.finish = True
        worker.join(timeout=10)
        assert result == [code]
        task = status('attended')
        assert task['owner'] == 'operator/explore'
        assert task['stop'] == ('uncertain' if outcome == 'uncertain' else 'confirmed')
        assert task['exploration_checkpoint_id'] == peers.received[0].hex()
        if outcome == 'canceled':
            assert task['cancel']['requester'] == 'operator/explore'
    finally:
        interrupted.set()
        peers.finish = True
        worker.join(timeout=10)
        node.destroy_node()


def test_explore_cli_reuses_a_checkpoint_after_confirmed_stop_and_reads_lost_submit(system, monkeypatch):
    from lekiwi_rmf.explore_client import ExploreClient

    peers, _, status, _, _ = system
    peers.abort = peers.finish = True
    node = ExploreClient(context=peers.context)
    try:
        assert node.run(threading.Event(), task_id='previous') == 1
        checkpoint = status('previous')['exploration_checkpoint_id']
        submit = node._call

        def lose_reply(operation, request, **kwargs):
            task = submit(operation, request, **kwargs)
            if operation == 'submit':
                raise TimeoutError('lost submit reply')
            return task

        monkeypatch.setattr(node, '_call', lose_reply)
        assert node.run(threading.Event(), task_id='continuation', resume='previous') == 1
        assert len(peers.received) == 2
        assert peers.requests[1].resume_task_id == checkpoint
        assert status('continuation')['exploration_checkpoint_id'] == checkpoint
    finally:
        node.destroy_node()


def test_arm_goals_plan_at_conservative_scaling():
    from lekiwi_rmf.task_capabilities import ARM_STATES, GROUP, REACH_JOINTS, _reach_goal

    goal = _reach_goal({'named': 'home'})
    assert goal.request.group_name == GROUP
    # The driver rejects a plan that exceeds the joint acceleration limits; full scaling lands on
    # the 3.0 rad/s^2 limit and overshoots. Both arm capabilities must request the safe scaling.
    assert goal.request.max_velocity_scaling_factor == 0.1
    assert goal.request.max_acceleration_scaling_factor == 0.1
    planned = {constraint.joint_name: constraint.position for constraint in goal.request.goal_constraints[0].joint_constraints}
    assert planned == {name: ARM_STATES['home'][name] for name in REACH_JOINTS}
