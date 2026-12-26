"""Durable physical execution through the negotiated task API (spec T-40..T-42, T-47..T-52); no motors.

Real ROS services, action servers, owner guard and SQLite journal; the action
servers are test doubles, so these prove the gateway's contract, not robot motion.
"""

import json
import math
import sqlite3
import threading
import time
from types import SimpleNamespace
from uuid import uuid4

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from rtabmap_msgs.msg import MapGraph
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

from lekiwi_rmf.action import Explore, RunSkill
from lekiwi_rmf.arm_start_guard import ArmStartGuard, SKILL_SCOPE_PREFIX
from lekiwi_rmf.exploration_owner_guard import ExplorationOwnerGuard
from lekiwi_rmf import object_map, robot_data
from lekiwi_rmf.object_detector import ObjectDetector
from lekiwi_rmf.perception_query import make_query
from lekiwi_rmf.spatial_memory_node import SpatialMemory
from lekiwi_rmf.srv import QuerySpatial, SetPerceptionQuery, TaskApi
from lekiwi_rmf.task_gateway import BODY_PROFILE, OBJECT_MAP_SCHEMA, TaskGateway
from lekiwi_rmf.task_journal import CAPABILITY_RESOURCES, TASK_API, Refused, TaskJournal
from ros_test_utils import release_graph
from test_spatial_memory_ros import graph, rtabmap_database
from test_task_gateway import Peers, wait as gateway_wait
from test_task_journal import SCHEMA_5_COLUMNS


def wait(predicate, timeout=20):
    # Each step here chains several service round trips; CI's single-process coverage run is slower.
    gateway_wait(predicate, timeout)


ARTIFACT = 'a' * 64
SKILL = {'skill_id': 'insert_peg', 'parameters': {}, 'version': 2, 'artifact_sha256': ARTIFACT}
REGISTRY = {name: {
    'version': 2, 'description': 'test double', 'status': status, 'kind': 'lerobot_policy',
    'checkpoint': f'{name}/2', 'artifact_sha256': ARTIFACT, 'action_names': ['arm_shoulder_pan'], 'cameras': [],
    'fps': 10, 'max_duration_sec': 5.0, 'max_joint_step_rad': 0.1,
    'parameters': {'depth_m': {'type': 'number', 'min': 0.0, 'max': 0.05}}}
    for name, status in (('insert_peg', 'qualified'), ('trial', 'experimental'))}


class ExecutionPeers(Peers):
    """The gateway test doubles plus a skill runner."""

    def __init__(self, context, arm_store):
        super().__init__(context)
        self._arm_scope = ArmStartGuard(self, path=arm_store)
        self.reject_skill = False
        self.skill_report = '{"arm_stopped":true,"base_stopped":true}'
        self.skilling = ActionServer(self, RunSkill, '/robot/skills/run', self.skill,
                                     goal_callback=lambda _: GoalResponse.REJECT if self.reject_skill
                                     else GoalResponse.ACCEPT,
                                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                                     callback_group=ReentrantCallbackGroup())

    def skill(self, goal):
        child = SimpleNamespace(goal_id=SimpleNamespace(uuid=list(uuid4().bytes)), request=FollowJointTrajectory.Goal())
        child.request.trajectory.header.frame_id = SKILL_SCOPE_PREFIX + bytes(goal.goal_id.uuid).hex()
        child.request.trajectory.points = [JointTrajectoryPoint()]
        self._arm_scope.begin(child)
        result = self.execute(goal, RunSkill.Result(outcome='finished', detail='ran to its end',
                                                    result_json=self.skill_report),
                              lambda: RunSkill.Feedback(stage='chunk'))
        try:
            stopped = json.loads(result.result_json).get('arm_stopped') is True
        except ValueError:
            stopped = False
        if stopped:
            self._arm_scope.finish(child)
        return result

    def destroy_node(self):
        self.skilling.destroy()
        self._arm_scope.close()
        return super().destroy_node()


class Robot:
    def __init__(self, tmp_path):
        self.context = Context()
        rclpy.init(context=self.context)
        self.path = str(tmp_path / 'tasks.sqlite3')
        self.registry = tmp_path / 'skills.yaml'
        self.registry.write_text(yaml.safe_dump({'skills': REGISTRY}))
        self.peers = ExecutionPeers(self.context, tmp_path / 'arm-scopes.db')
        self.guard = ExplorationOwnerGuard(context=self.context)
        self.client = Node('execution_client', context=self.context)
        self.extra_nodes = []
        self.resources = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.client.create_subscription(String, '/robot/resources',
                                        lambda message: self.resources.append(json.loads(message.data)), latched)
        self.executor = MultiThreadedExecutor(num_threads=6, context=self.context)
        for node in (self.peers, self.guard, self.client):
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.api_clients = {name: self.client.create_client(TaskApi, service) for name, service in TASK_API.items()}
        self.capabilities = self.client.create_client(Trigger, '/robot/capabilities')
        self.gateway = None
        self.start_gateway()
        wait(lambda: all(self.gateway._action_clients[name].server_is_ready() for name in ('explore', 'skill')))

    def start_gateway(self):
        self.gateway = TaskGateway(context=self.context, parameter_overrides=[
            Parameter('database_path', value=self.path), Parameter('allow_skills', value=True),
            Parameter('registry_file', value=str(self.registry))])
        self.gateway_executor = SingleThreadedExecutor(context=self.context)
        self.gateway_executor.add_node(self.gateway)
        self.gateway_thread = threading.Thread(target=self.gateway_executor.spin, daemon=True)
        self.gateway_thread.start()
        wait(lambda: all(client.service_is_ready() for client in self.api_clients.values())
             and self.gateway._exploration_defaults is not None and self.gateway._search_defaults is not None)

    def stop_gateway(self):
        gateway, self.gateway = self.gateway, None
        release_graph(executor=self.gateway_executor, thread=self.gateway_thread, nodes=(gateway,))

    def restart(self):
        self.stop_gateway()
        self.start_gateway()

    def close(self):
        self.peers.finish = True
        # Both executors stop before any node is destroyed, so no callback meets a destroyed peer.
        try:
            release_graph(executor=self.gateway_executor, thread=self.gateway_thread)
        finally:
            nodes = (self.client, self.peers, self.guard, *self.extra_nodes)
            if self.gateway is not None:
                nodes = (self.gateway, *nodes)
            release_graph(executor=self.executor, thread=self.thread, nodes=nodes, context=self.context)

    def call(self, client, request):
        future = client.call_async(request)
        wait(future.done)
        return future.result()

    def api(self, name, schema=2, **payload):
        reply = self.call(self.api_clients[name], TaskApi.Request(schema=schema, request_json=json.dumps(payload)))
        return SimpleNamespace(ok=reply.ok, error=reply.error, detail=reply.detail, schema=reply.schema,
                               data=json.loads(reply.response_json or '{}'))

    def submit(self, task_id='task-1', capability='explore', parameters=None, owner='agent-a', **extra):
        return self.api('submit', task_id=task_id, capability=capability, parameters=parameters or {},
                        owner=owner, **extra)

    def status(self, task_id='task-1', **extra):
        reply = self.api('status', task_id=task_id, **extra)
        assert reply.ok, reply.detail
        return reply.data['task']

    def journal_rows(self):
        with sqlite3.connect(self.path) as database:
            return [row[0] for row in database.execute('SELECT id FROM tasks')]

    def capability_catalog(self):
        return json.loads(self.call(self.capabilities, Trigger.Request()).message)


@pytest.fixture
def robot(tmp_path):
    robot = Robot(tmp_path)
    yield robot
    robot.close()


def running(robot, task_id='task-1'):
    # The execution phase includes dispatch before the action acceptance reply.
    wait(lambda: robot.status(task_id)['state'] == 'running')


def test_capabilities_declare_resources_effects_and_the_task_schema(robot):
    catalog = robot.capability_catalog()
    assert catalog['schema'] == 1 and catalog['task_api']['schemas'] == [2]
    assert catalog['task_api']['services'] == TASK_API
    exposed = {name for name, _ in robot.client.get_service_names_and_types()}
    assert set(TASK_API.values()) <= exposed
    assert not exposed.intersection({'/robot/tasks/submit', '/robot/tasks/get', '/robot/tasks/cancel'})
    assert catalog['task_api']['body_profile']['id'] == BODY_PROFILE
    entries = {entry['name']: entry for entry in catalog['capabilities']}
    assert entries['search']['resources'] == ['base', 'perception_query']
    assert entries['skill']['resources'] == ['arm', 'base']
    assert entries['skill']['implementation_kinds'] == ['lerobot_policy']
    # Only what admission accepts is advertised: the qualified entry, with the version a plan can pin.
    assert [(skill['skill_id'], skill['version']) for skill in entries['skill']['skills']] == [('insert_peg', 2)]
    assert catalog['observations']['services']['prepare'] == '/robot/observations/prepare'
    # The gateway states what it can observe: each observation carries its own grounding, and the
    # object map and the robot's pose are advertised with the availability of their services.
    assert catalog['observations']['grounding'] == 'per_observation'
    assert OBJECT_MAP_SCHEMA == object_map.SCHEMA
    assert {name: catalog['objects'][name] for name in catalog['objects'] if name != 'description'} == {
        'available': False, 'schema': 'lekiwi.object_map/1', 'service': '/robot/objects/query',
        'type': 'lekiwi_rmf/srv/QuerySpatial', 'estimates': 'local_landmark', 'verification': 'last_observed',
        'qualified': 'per_object', 'navigate_target': 'object'}
    assert catalog['spatial']['service'] == '/robot/spatial/query' and not catalog['spatial']['available']
    assert catalog['spatial']['pose'] == {'request': {'op': 'pose'}}
    assert entries['navigate']['targets']['object'] == {
        'available': False, 'service': '/robot/objects/query', 'map': '/map', 'max_sigma_ratio': 0.5,
        'max_age_sec': 5.0}
    assert entries['navigate']['effects']['reversibility'] == 'reversible'
    assert entries['skill']['effects']['undeclared']['reversibility'] == 'irreversible'
    assert entries['navigate']['units']['yaw'] == 'rad' and entries['navigate']['frame'] == 'map'
    assert catalog['task_api']['resources'] == {'base': None, 'arm': None, 'perception_query': None}


@pytest.mark.parametrize('capability,parameters,extra,code', [
    ('navigate', {'x': 1, 'y': 0}, {'body_profile': 'lekiwi:0000000000000000'}, 'body_profile_mismatch'),
    ('navigate', {'x': 1, 'y': 0}, {'frame': 'odom'}, 'map_unaligned'),
    ('navigate', {'x': 1, 'y': 0}, {'units': 'imperial'}, 'unit_mismatch'),
    ('navigate', {'x': 1, 'y': 0}, {'resources': ['arm']}, 'resource_mismatch'),
    ('navigate', {'x': 1, 'y': 0, 'max_travel_m': 2}, {}, 'precondition_failed'),
    ('navigate', {'x': 'one', 'y': 0}, {}, 'invalid_request'),
    ('explore', {}, {'authority': 'Bearer ' + 'x' * 200}, 'invalid_request'),
])
def test_t40_incompatible_requests_are_refused_before_dispatch(robot, capability, parameters, extra, code):
    for operation in ('validate', 'submit'):
        reply = robot.api(operation, task_id='bad', capability=capability, parameters=parameters,
                          owner='agent-a', **extra)
        assert not reply.ok and reply.error == code, reply.detail
    assert robot.journal_rows() == [] and robot.peers.received == []


@pytest.mark.parametrize('parameters,code', [
    ({**SKILL, 'skill_id': 'unknown_skill'}, 'competence_insufficient'),
    ({**SKILL, 'skill_id': 'trial'}, 'competence_insufficient'),
    ({**SKILL, 'version': 1}, 'competence_insufficient'),
    ({**SKILL, 'artifact_sha256': 'b' * 64}, 'competence_insufficient'),
    ({**SKILL, 'parameters': {'depth_m': 0.5}}, 'invalid_request'),
    ({**SKILL, 'parameters': {'speed': 1}}, 'invalid_request'),
    ({**SKILL, 'version': '2'}, 'invalid_request'),
    ({'skill_id': 'insert_peg'}, 'invalid_request'),
])
def test_a_skill_the_runner_would_reject_is_refused_before_anything_is_held(robot, parameters, code):
    for operation in ('validate', 'submit'):
        reply = robot.api(operation, task_id='bad', capability='skill', parameters=parameters, owner='agent-a')
        assert not reply.ok and reply.error == code, reply.detail
    assert robot.journal_rows() == [] and robot.peers.received == []
    assert robot.capability_catalog()['task_api']['resources']['arm'] is None


def test_a_qualified_skill_is_admitted_with_the_pins_its_plan_was_made_for(robot):
    pinned = {'skill_id': 'insert_peg', 'parameters': {'depth_m': 0.01}, 'version': 2, 'artifact_sha256': ARTIFACT}
    reply = robot.api('validate', task_id='peg', capability='skill', parameters=pinned, owner='agent-a')
    assert reply.ok and reply.data['valid'], reply.detail
    assert robot.submit('peg', 'skill', pinned).ok
    running(robot, 'peg')
    sent = robot.peers.requests[0]
    assert (sent.skill_id, sent.version, sent.artifact_sha256) == ('insert_peg', 2, ARTIFACT)
    assert json.loads(sent.parameters_json) == {'depth_m': 0.01}
    assert robot.status('peg')['detail'] == 'chunk'


def test_a_goal_the_runner_rejects_leaves_nothing_to_compensate(robot):
    robot.peers.reject_skill = True
    assert robot.submit('weld', 'skill', SKILL).ok
    wait(lambda: robot.status('weld')['state'] == 'failed')
    view = robot.status('weld')
    assert view['result'] == {'goal_rejected': True, 'reason_code': 'goal_rejected'}
    assert view['reason_code'] == 'goal_rejected' and not view['compensation_required']
    assert not view['holding_resources'] and robot.peers.received == []


@pytest.mark.parametrize('report,arm,base,abort', [
    ('{"arm_stopped":false,"base_stopped":true}', False, True, True),
    ('{"arm_stopped":true,"base_stopped":false}', True, False, False),
    ('{"arm_stopped":true}', True, False, False), ('not json', False, False, False),
])
def test_a_skill_that_ends_without_both_stop_proofs_keeps_its_resources(robot, report, arm, base, abort):
    robot.peers.skill_report, robot.peers.abort, robot.peers.finish = report, abort, True
    assert robot.submit('weld', 'skill', SKILL).ok
    wait(lambda: robot.status('weld')['state'] == 'unknown')
    view = robot.status('weld')
    assert view['result']['arm_stopped'] is arm and view['result']['base_stopped'] is base
    assert view['reason_code'] == ('base_stop_unconfirmed' if arm else 'arm_stop_unconfirmed')
    assert view['stop'] == 'uncertain' and view['execution']['phase'] == 'uncertain' and view['holding_resources']
    assert robot.capability_catalog()['task_api']['resources']['arm']['task_id'] == 'weld'
    for capability, parameters in (('skill', SKILL), ('navigate', {'x': 0, 'y': 0})):
        assert robot.submit('next', capability, parameters).error == 'execution_uncertain'
    # Neither a cancel, the server's repeated answer nor a gateway restart turns it into a stop.
    assert robot.api('cancel', task_id='weld').data['stop'] == 'uncertain'
    robot.restart()
    view = robot.status('weld')
    assert view['state'] == 'unknown' and view['stop'] == 'uncertain' and view['holding_resources']
    assert robot.submit('next', 'navigate', {'x': 0, 'y': 0}).error == 'execution_uncertain'


def test_a_skill_releases_on_a_terminal_result_with_both_measured_stop_proofs(robot):
    robot.peers.finish = True
    assert robot.submit('confirmed', 'skill', SKILL).ok
    wait(lambda: robot.status('confirmed')['state'] == 'succeeded')
    view = robot.status('confirmed')
    assert view['stop'] == 'confirmed' and not view['holding_resources']


def test_t40_validate_does_not_admit_and_schema_is_negotiated(robot):
    reply = robot.api('validate', task_id='probe', capability='search', parameters={'query': 'cup'},
                      owner='agent-a', resources=['perception_query', 'base'], frame='map', units='si',
                      body_profile=BODY_PROFILE)
    assert reply.ok and reply.data['valid'] and reply.data['existing'] is None
    assert reply.data['request']['resources'] == ['base', 'perception_query']
    assert robot.api('status', task_id='probe').error == 'not_found'
    # A client speaking another schema is told so; the payload is never guessed at.
    for schema in (0, 1, 3):
        refused = robot.api('submit', schema=schema, task_id='probe', capability='explore', owner='agent-a')
        assert not refused.ok and refused.error == 'schema_incompatible' and refused.data['supported'] == [2]
    assert robot.journal_rows() == []


def test_t41_t49_contending_capabilities_are_serialized_by_resource(robot):
    assert robot.submit(owner='agent-a').ok
    running(robot)
    for task_id, capability, parameters in (('skill', 'skill', SKILL), ('search', 'search', {'query': 'cup'}),
                                           ('navigation', 'navigate', {'x': 0, 'y': 0})):
        for operation in ('validate', 'submit'):
            refused = robot.api(operation, task_id=task_id, capability=capability, parameters=parameters, owner='agent-b')
            assert refused.error == 'resource_busy', refused.detail
            assert refused.data['holders'][0] == {'resource': 'base', 'task_id': 'task-1', 'owner': 'agent-a',
                                                  'generation': 1, 'state': 'running'}
    wait(lambda: any(state['resources']['base'] for state in robot.resources))
    robot.peers.finish = True
    wait(lambda: robot.status()['state'] == 'succeeded')
    robot.peers.finish = False
    # The released base can now serve a search, which also reserves the perception query.
    assert robot.submit('search', 'search', {'query': 'cup'}, owner='agent-b').ok
    wait(lambda: (robot.resources[-1]['resources']['perception_query'] or {}).get('task_id') == 'search')
    wait(lambda: len(robot.peers.received) == 2)


@pytest.mark.parametrize('end', ['succeeded', 'canceled', 'failed', 'restart'])
def test_a_search_reserves_the_query_with_its_label_until_it_is_terminal(robot, end):
    """The detector asks for the reserved label and restores its own query when the holder is gone."""
    def reserved():
        return robot.resources[-1]['resources']['perception_query']

    if end == 'failed':
        robot.peers.abort, robot.peers.cause = True, 'closed_vocabulary'
    assert robot.submit('find', 'search', {'query': 'my keys'}, owner='agent-a').ok
    wait(lambda: reserved() is not None)
    # From admission, before the search runs: the base holder states no query.
    assert reserved()['task_id'] == 'find' and reserved()['query'] == ['my keys']
    assert 'query' not in robot.resources[-1]['resources']['base']
    running(robot, 'find')
    if end == 'restart':
        # The journal keeps the reservation, so a new gateway publishes the same holder and label.
        robot.restart()
        wait(lambda: robot.status('find')['state'] == 'running')
        assert reserved()['query'] == ['my keys'] and reserved()['task_id'] == 'find'
        end = 'succeeded'
    if end == 'canceled':
        assert robot.api('cancel', task_id='find').ok
    else:
        robot.peers.finish = True
    wait(lambda: robot.status('find')['state'] == end)
    wait(lambda: reserved() is None)
    view = robot.status('find')
    assert not view['holding_resources']
    if end == 'failed':
        # The executor's cause narrows its `incapable` outcome; both stay in the result.
        assert view['reason_code'] == 'closed_vocabulary'
        assert (view['result']['outcome'], view['result']['cause']) == ('incapable', 'closed_vocabulary')


def test_t49_two_agents_racing_for_overlapping_resources_get_one_grant(robot):
    barrier, replies = threading.Barrier(2), {}

    def race(owner, task_id, capability, parameters):
        barrier.wait()
        replies[owner] = robot.submit(task_id, capability, parameters, owner=owner)

    threads = [threading.Thread(target=race, args=args) for args in (
        ('agent-a', 'skill', 'skill', SKILL), ('agent-b', 'search', 'search', {'query': 'cup'}))]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=10)
    granted = [owner for owner, reply in replies.items() if reply.ok]
    refused = [reply for reply in replies.values() if not reply.ok]
    assert len(granted) == 1 and len(refused) == 1
    assert refused[0].error == 'resource_busy' and refused[0].data['holders'][0]['owner'] == granted[0]
    wait(lambda: len(robot.peers.received) == 1)
    time.sleep(0.5)
    assert len(robot.peers.received) == 1


@pytest.mark.parametrize('goal', [None, {'id': 'goal-7', 'revision': 2}])
def test_t47_lost_reply_after_admission_reconciles_without_a_second_command(robot, goal):
    first = robot.submit(goal=goal)
    assert first.ok and first.data['admitted']
    assert first.data['task']['api_schema'] == 2
    running(robot)
    # The client never saw the reply; it retries with the same identity.
    retry = robot.submit(goal=goal, owner='agent-a')
    assert retry.ok and retry.data['existing'] and retry.data['task']['generation'] == first.data['task']['generation']
    conflict = robot.submit(goal={'id': 'goal-7', 'revision': 3})
    assert not conflict.ok and conflict.error == 'identity_conflict'
    events = robot.api('events', task_id='task-1').data['events']
    assert [event['kind'] for event in events].count('dispatched') == 1
    cancel = robot.api('cancel', task_id='task-1', generation=first.data['task']['generation'])
    assert cancel.ok and cancel.data['accepted']
    wait(lambda: robot.status('task-1')['stop'] == 'confirmed')
    final = robot.status('task-1')
    assert final['state'] == 'canceled' and final['cancel'] == cancel.data['receipt']
    assert len(robot.peers.received) == 1


def restore_opening_task(robot, task_id, goal_id):
    robot.stop_gateway()
    try:
        journal = TaskJournal(robot.path)
        try:
            row = journal.admit(task_id, 'explore', '{}', goal_id, resources=CAPABILITY_RESOURCES['explore'])
        finally:
            journal.close()
        with sqlite3.connect(robot.path) as database:
            # Reproduce the original row and receipt format on disk.
            database.execute('UPDATE tasks SET api_schema=1 WHERE id=?', (task_id,))
    finally:
        robot.start_gateway()
    return row['generation']


def test_restored_task_from_opening_gateway_remains_readable_and_stoppable(robot):
    original_goal = uuid4().bytes
    generation = restore_opening_task(robot, 'opening', original_goal)
    running(robot, 'opening')
    current = robot.status('opening')
    assert (current['task_id'], current['generation'], current['api_schema']) == ('opening', generation, 1)
    assert robot.submit('opening').error == 'identity_conflict'
    cancel = robot.api('cancel', task_id='opening', generation=generation, requester='operator')
    assert cancel.ok and cancel.data['accepted']
    assert cancel.data['receipt']['task_id'] == 'opening'
    assert cancel.data['receipt']['generation'] == generation
    wait(lambda: robot.status('opening')['state'] == 'canceled')
    assert robot.status('opening')['stop'] == 'confirmed'
    assert robot.peers.received == [original_goal]
    assert robot.journal_rows() == ['opening']


@pytest.fixture
def restored_before_cancel_receipts(robot, tmp_path):
    deadline = robot.submit('deadline', 'navigate', {'x': 1, 'y': 0, 'deadline_unix_sec': time.time() + 2})
    assert deadline.ok, deadline.detail
    wait(lambda: len(robot.peers.completed) == 1 and robot.status('deadline')['stop'] == 'confirmed')
    assert robot.status('deadline')['reason_code'] == 'budget_exhausted'

    robot.peers.hold_cancel = True
    assert robot.submit().ok
    running(robot)
    wait(lambda: len(robot.peers.received) == 2)
    original_goals = robot.peers.received.copy()

    robot.stop_gateway()
    with sqlite3.connect(robot.path) as database:
        for column in SCHEMA_5_COLUMNS:
            database.execute(f'ALTER TABLE tasks DROP COLUMN {column}')
        database.execute('DROP TABLE events')
        database.execute('DROP TABLE meta')
        database.execute('PRAGMA user_version=4')
        database.execute("UPDATE tasks SET cancel_requested=1, state='canceling' WHERE id='task-1'")
    policy = robot_data.load_policy()
    policy['stores']['task_journal']['path'] = 'tasks.sqlite3'
    backup = tmp_path / 'historical-backup'
    robot_data.backup(tmp_path, backup, policy=policy)
    assert robot_data.restore(backup, tmp_path, policy=policy)['verification']['healthy']
    robot.start_gateway()

    return robot, original_goals


def test_restore_before_receipts_preserves_cancel_intent_and_stop_proof(restored_before_cancel_receipts):
    robot, original_goals = restored_before_cancel_receipts

    # The restored intent can request a stop, but the journal has no old receipt to report.
    current = robot.status()
    assert (current['api_schema'], current['generation']) == (1, 0)
    assert current['cancel'] is None and current['cancel_reason'] == 'requested'
    assert current['stop'] in ('uncertain', 'stopping') and current['holding_resources']
    terminal = robot.api('cancel', task_id='deadline')
    assert terminal.ok and not terminal.data['accepted'] and terminal.data['receipt'] is None
    assert terminal.data['task']['cancel_reason'] == 'deadline'
    assert terminal.data['task']['reason_code'] == 'budget_exhausted'
    assert terminal.data['stop'] == 'confirmed'

    cancel = robot.api('cancel', task_id='task-1', generation=current['generation'], requester='operator')
    receipt = cancel.data['receipt']
    assert cancel.ok and cancel.data['accepted']
    assert receipt['receipt_id'] and receipt['task_id'] == 'task-1'
    assert receipt['generation'] == current['generation'] and receipt['requester'] == 'operator'
    assert robot.api('cancel', task_id='task-1').data['receipt'] == receipt
    assert robot.status()['cancel'] == receipt

    robot.peers.hold_cancel = False
    wait(lambda: robot.status()['stop'] == 'confirmed')
    assert robot.status()['state'] == 'canceled'
    assert robot.status()['cancel'] == receipt
    assert robot.peers.received == original_goals


@pytest.mark.parametrize('capability,parameters', [('explore', {}), ('search', {'query': 'cup'}), ('skill', SKILL)])
def test_t48_restart_between_journal_and_dispatch_never_invents_an_outcome(robot, capability, parameters):
    for timer in robot.gateway.timers:
        timer.cancel()
    assert robot.submit(capability=capability, parameters=parameters).ok
    assert robot.status()['execution']['phase'] == 'admitted'
    # Crash after the dispatch marker committed but before the goal left the process.
    robot.gateway._journal.mark_dispatched('task-1', robot.gateway._server_id(capability))
    robot.restart()
    wait(lambda: robot.status()['state'] == 'unknown')
    view = robot.status()
    assert view['execution'] == {'phase': 'uncertain', 'dispatched': True, 'outcome': None}
    assert view['stop'] == 'uncertain' and view['holding_resources']
    blocked = robot.submit('task-2', 'navigate', {'x': 0, 'y': 0})
    assert blocked.error == 'execution_uncertain'
    # A denied parent goal leaves the child controller's stop unproven.
    time.sleep(3.5)
    assert robot.status()['state'] == 'unknown' and robot.status()['holding_resources']
    assert robot.peers.received == []


def test_t50_stale_generation_and_late_callback_cannot_overwrite_the_new_execution(robot):
    first = robot.submit().data['task']
    running(robot)
    handed = robot.api('transfer', task_id='task-1', generation=first['generation'], owner='agent-a',
                       new_owner='agent-b', checkpoint={'summary': 'agent-b continues the exploration'})
    assert handed.ok and handed.data['generation'] > first['generation']
    stale = robot.api('cancel', task_id='', generation=first['generation'], requester='agent-a')
    assert stale.error == 'stale_generation' and stale.data['owner'] == 'agent-b'
    assert robot.api('transfer', task_id='task-1', generation=first['generation'], owner='agent-a',
                     new_owner='agent-a', checkpoint={'summary': 'take it back'}).error == 'stale_generation'
    # A late result for a superseded attempt UUID arrives after the current attempt started.
    late = Future()
    late.set_result(Explore.Impl.GetResultService.Response(status=GoalStatus.STATUS_SUCCEEDED,
                                                           result=Explore.Result(complete=True)))
    robot.gateway._replies.put(('result', 'task-1', bytes(16), '', late))
    wait(lambda: any(event['kind'] == 'late_reply' for event in robot.api('events', task_id='task-1').data['events']))
    view = robot.status()
    assert view['state'] == 'running' and view['cancel'] is None and view['owner'] == 'agent-b'
    assert robot.api('cancel', task_id='task-1', generation=handed.data['generation'], requester='agent-b').data['accepted']
    wait(lambda: robot.status()['state'] == 'canceled')


def test_t51_cancel_receipt_is_queryable_and_the_stop_is_confirmed_separately(robot):
    robot.peers.hold_cancel = True
    assert robot.submit().ok
    running(robot)
    cancel = robot.api('cancel', task_id='task-1', requester='user')
    assert cancel.ok and cancel.data['accepted'] and cancel.data['stop'] == 'stopping'
    receipt = cancel.data['receipt']
    assert receipt['receipt_id'] and receipt['requester'] == 'user'
    assert robot.api('cancel', task_id='task-1').data['receipt'] == receipt
    time.sleep(0.5)
    view = robot.status()
    # Requested is not stopped: the executor has not confirmed termination yet.
    assert view['stop'] == 'stopping' and view['state'] == 'canceling' and view['cancel'] == receipt
    assert view['cancel_reason'] == 'requested'
    robot.peers.hold_cancel = False
    wait(lambda: robot.status()['stop'] == 'confirmed')
    view = robot.status()
    assert view['execution']['phase'] == 'stopped' and view['cancel'] == receipt and not view['holding_resources']
    assert view['times']['finished_at'] >= receipt['requested_at']
    kinds = [event['kind'] for event in robot.api('events', task_id='task-1').data['events']]
    assert kinds.count('cancel_requested') == 1 and len(robot.peers.received) == 1


def test_t42_t52_handoff_reconciles_then_compensation_does_not_hide_failure(robot):
    first = robot.submit('weld', 'skill', SKILL, owner='agent-a', goal={'id': 'join-parts', 'revision': 1}).data['task']
    assert first['effects']['reversibility'] == 'irreversible'
    running(robot, 'weld')
    checkpoint = {'summary': 'weld started on part 3; verification pending', 'progress': {'chunks': 1},
                  'pending_verifications': ['joint_strength'], 'resources': first['resources']}
    handed = robot.api('transfer', task_id='weld', generation=first['generation'], owner='agent-a',
                       new_owner='agent-b', checkpoint=checkpoint)
    generation = handed.data['generation']
    robot.peers.abort = True
    robot.peers.finish = True
    wait(lambda: robot.status('weld')['state'] == 'failed')
    plan = {'intent': 'isolate', 'steps': [{'capability': 'navigate', 'parameters': {'x': 0, 'y': 0}}],
            'note': 'back away and leave the part for inspection'}
    # The successor has not read the journal yet, so it may not act.
    early = robot.api('compensate', task_id='weld', generation=generation, owner='agent-b', plan=plan)
    assert early.error == 'execution_uncertain'
    events = robot.api('events', task_id='weld', cursor=0, generation=generation).data
    assert 'handoff' in [event['kind'] for event in events['events']]
    view = robot.status('weld')
    assert view['reconciled'] and view['checkpoint'] == checkpoint and view['compensation_required']
    # A material change cannot be rolled back by running the trajectory in reverse.
    restore = robot.api('compensate', task_id='weld', generation=generation, owner='agent-b',
                        plan={'intent': 'restore', 'steps': []})
    assert restore.error == 'irreversible_effect'
    assert robot.api('compensate', task_id='weld', generation=first['generation'], owner='agent-a',
                     plan=plan).error == 'stale_generation'
    recorded = robot.api('compensate', task_id='weld', generation=generation, owner='agent-b', plan=plan)
    assert recorded.ok and recorded.data['task']['compensation']['material_rollback'] is False
    # A lost reply is retried with the same plan; another plan never replaces the recorded one.
    assert robot.api('compensate', task_id='weld', generation=generation, owner='agent-b', plan=plan).ok
    assert robot.api('compensate', task_id='weld', generation=generation, owner='agent-b',
                     plan={**plan, 'steps': []}).error == 'identity_conflict'
    compensates = {'task_id': 'weld', 'generation': generation}
    # A step is the plan's next step with exactly its parameters, not any task of that capability.
    for capability, parameters in (('navigate', {'x': 5, 'y': 0}), ('explore', {})):
        for operation in ('validate', 'submit'):
            other = robot.api(operation, task_id='elsewhere', capability=capability, parameters=parameters,
                              owner='agent-b', compensates=compensates)
            proof = {'accepted': False} if operation == 'submit' else {}
            assert other.error == 'precondition_failed' and other.data == {
                'step': 0, 'retryable': False, 'next_condition': 'fix_request', **proof}, other.detail
    # A failed step leaves the plan open: a new task runs the same step again.
    assert robot.submit('away-1', 'navigate', {'x': 0, 'y': 0}, owner='agent-b', compensates=compensates).ok
    wait(lambda: robot.status('weld')['compensation']['status'] == 'failed')
    robot.peers.abort = robot.peers.finish = False
    away = robot.submit('away', 'navigate', {'x': 0, 'y': 0}, owner='agent-b', compensates=compensates)
    assert away.ok, away.detail
    assert robot.status('weld')['compensation']['status'] == 'in_progress'
    assert robot.submit('again', 'navigate', {'x': 0, 'y': 0}, owner='agent-b',
                        compensates=compensates).error == 'precondition_failed'
    running(robot, 'away')
    robot.peers.finish = True
    wait(lambda: robot.status('weld')['compensation']['status'] == 'succeeded')
    assert robot.status('weld')['compensation']['tasks'] == {'away-1': 'failed', 'away': 'succeeded'}
    assert robot.submit('more', 'navigate', {'x': 0, 'y': 0}, owner='agent-b',
                        compensates=compensates).error == 'precondition_failed'
    started = [event['data'] for event in robot.api('events', task_id='weld').data['events']
               if event['kind'] == 'compensation_started']
    assert started == [{'task_id': 'away-1', 'step': 0}, {'task_id': 'away', 'step': 0}]
    view = robot.status('weld')
    assert view['state'] == 'failed' and view['execution']['outcome'] == 'failed'
    assert view['goal'] == {'id': 'join-parts', 'revision': 1, 'verified': None, 'verifier': 'recuriant'}
    assert view['compensation']['counts_as_goal_success'] is False and not view['compensation_required']


def test_reserved_perception_query_refuses_direct_changes():
    holder = {'task_id': 'search', 'owner': 'agent-a', 'generation': 3, 'state': 'running'}
    query = make_query(['cup'])
    detector = object.__new__(ObjectDetector)
    detector._query_lock = threading.Lock()
    detector._query = detector._manual_query = query
    detector._query_holder = detector._reserved = detector._lease = None
    detector._released_leases = {}
    detector._detector = SimpleNamespace(default_query=query)
    detector._publish_profile = lambda: None
    detector.get_logger = lambda: SimpleNamespace(warning=print, info=print, error=print)
    omitted = detector._set_query(SetPerceptionQuery.Request(labels=['mug']), SetPerceptionQuery.Response())
    assert not omitted.success and not omitted.retryable and detector._query is query
    request = SetPerceptionQuery.Request(operation=SetPerceptionQuery.Request.SET, labels=['mug'])
    message = String(data=json.dumps({'schema': 1, 'resources': {'base': holder, 'perception_query': holder}}))
    ObjectDetector._resources_message(detector, message)
    response = detector._set_query(request, SetPerceptionQuery.Response())
    assert not response.success and response.retryable and detector._query is query
    ObjectDetector._resources_message(detector, String(data='not json'))
    assert detector._query_holder == {'task_id': 'unknown'}
    ObjectDetector._resources_message(detector, String(data=json.dumps(
        {'schema': 1, 'resources': {'base': None, 'perception_query': None}})))
    response = detector._set_query(request, SetPerceptionQuery.Response())
    assert response.success and list(response.labels) == ['mug']


# Requests that state every parameter of every capability; the manifest decides what happens at each bound.
EXAMPLES = {
    'navigate': [{'x': 1.0, 'y': 2.0, 'yaw': 0.5, 'deadline_unix_sec': 60, 'max_travel_m': 5},
                 {'waypoint': 'bench'},
                 {'place': 'bench', 'map_id': 'a' * 64, 'map_epoch': 'c' * 32},
                 {'target': {'anchored': {'map_pose': {'x': 1, 'y': 2, 'yaw': 0.1}, 'site_ref': 'home',
                                          'map_ref': 'map-1', 'revision': 'revision-1'}}},
                 {'target': {'point': {'x': 1, 'y': 2}, 'standoff_m': 0.6}},
                 {'target': {'object': {'object_id': 'c' * 32, 'standoff_m': 0.6}}}],
    'explore': [{'revisit_known': True, 'max_duration_sec': 5, 'max_radius_m': 2,
                 'region': {'x': 0, 'y': 0, 'radius_m': 1}}, {'resume_task_id': 'a' * 32}],
    'search': [{'query': 'cup', 'region': {'x': 0, 'y': 0, 'radius_m': 1}, 'max_duration_sec': 5,
                'max_travel_m': 2, 'target_coverage': 0.5, 'minimum_score': 0.6, 'minimum_blue_fraction': 0.4,
                'deadline_unix_sec': 60, 'camera_id': 'front', 'camera_sha256': 'e' * 64,
                'map_id': 'a' * 64, 'map_epoch': 'c' * 32,
                'recognizers': [['a' * 64, 'b' * 64]]}],
    'skill': [{'skill_id': 'insert_peg', 'parameters': {}, 'version': 2, 'artifact_sha256': ARTIFACT}],
    'reach': [{'joints': {'arm_shoulder_pan': 0.2, 'arm_shoulder_lift': 0.5, 'arm_elbow_flex': -0.4,
                          'arm_wrist_flex': 0.3, 'arm_wrist_roll': 0.0},
               'deadline_unix_sec': 60}, {'named': 'home'}],
    'gripper': [{'state': 'open'}, {'position_rad': 0.5}],
    'arm_jog': [{'joint': 'arm_elbow_flex', 'position_rad': -0.3, 'duration_sec': 0.4}],
    'capture': [{'camera': 'front', 'label': 'evidence', 'max_age_sec': 1.0}],
}
ABSENT = object()


def stated(schema, values, path=()):
    """Every (path, descriptor, enclosing descriptor, enclosing values) of a request."""
    for name, value in values.items():
        item = schema['properties'][name]
        yield (*path, name), item, schema, values
        if 'properties' in item:
            yield from stated(item, value, (*path, name))


def declared(schema, path=()):
    for name, item in schema['properties'].items():
        yield (*path, name)
        if 'properties' in item:
            yield from declared(item, (*path, name))


def changed(values, path, value):
    values = json.loads(json.dumps(values))
    holder = values
    for name in path[:-1]:
        holder = holder[name]
    if value is ABSENT:
        del holder[path[-1]]
    else:
        holder[path[-1]] = value
    return values


def boundaries(item):
    """What a parameter descriptor promises: (value, accepted) at and just past each bound it states."""
    cases = [(wrong, False) for wrong in {
        'number': ('1', True, None, float('nan')), 'integer': (1.5, True, '1'), 'boolean': (1, 'true'),
        'string': (7, None), 'object': ([], 'x'),
        'recognizer_pairs': ([], 'x', [['a' * 64]], [['a' * 64, 'b' * 64]] * 2)}[item['type']]]
    ahead = item.get('max_ahead_sec')
    if 'min' in item:
        cases += [(item['min'], True), (math.nextafter(item['min'], -math.inf), False)]
    if 'exclusive_min' in item:
        cases.append((item['exclusive_min'], False))
        if not ahead:
            cases.append((math.nextafter(item['exclusive_min'], math.inf), True))
    if 'max' in item:
        cases += [(item['max'], True), (math.nextafter(item['max'], math.inf), False)]
    if 'enum' in item:
        cases += [*((member, True) for member in item['enum']), ('no such member', False)]
    if 'pattern' in item:
        cases.append(('!', False))
    if 'max_length' in item:
        cases += [('x' * item['max_length'], True), ('x' * (item['max_length'] + 1), False)]
    if item.get('min_length'):
        cases.append(('   ', False))
    if ahead:
        cases += [(time.time() + ahead - 5, True), (time.time() + ahead + 5, False), (time.time() - 5, False)]
    return cases


def test_validation_enforces_exactly_the_schema_the_manifest_publishes(tmp_path):
    context = Context()
    rclpy.init(context=context)
    gateway = TaskGateway(context=context, parameter_overrides=[
        Parameter('database_path', value=str(tmp_path / 'tasks.sqlite3'))])
    # This test probes wire boundaries, before checking live instruments and localization.
    from lekiwi_rmf.task_capabilities import CAPABILITIES
    saved_checks = {name: CAPABILITIES[name].pop('check') for name in ('navigate', 'search', 'arm_jog')
                    if 'check' in CAPABILITIES[name]}
    gateway._enabled['arm_jog'] = False
    # Tracked limits of this deployment are part of the published schema.
    gateway._exploration_defaults = {'max_duration_sec': 60.0, 'max_radius_m': 3.0}
    gateway._search_defaults = {'max_duration_sec': 60.0, 'max_travel_m': 20.0, 'target_coverage': 0.9}

    def refusal(capability, values):
        # Nothing can run here, so a request the schema accepts ends at
        # `capability_unavailable`; capture first has to find a fresh frame.
        with pytest.raises(Refused) as caught:
            gateway._admit({'task_id': 'probe', 'capability': capability, 'parameters': values, 'owner': 'agent-a'},
                           dry_run=True)
        return caught.value

    def accepted(code, capability):
        return code == ('precondition_failed' if capability == 'capture' else 'capability_unavailable')

    try:
        manifest = json.loads(gateway._capabilities(None, Trigger.Response()).message)
        entries = {entry['name']: entry for entry in manifest['capabilities']}
        assert set(entries) == set(EXAMPLES)
        assert entries['explore']['schema']['properties']['max_radius_m']['max'] == 3.0
        assert entries['search']['schema']['properties']['max_travel_m']['max'] == 20.0
        for capability, examples in EXAMPLES.items():
            schema, seen = entries[capability]['schema'], set()
            for example in examples:
                if 'deadline_unix_sec' in example:
                    example = {**example, 'deadline_unix_sec': time.time() + example['deadline_unix_sec']}
                assert accepted(refusal(capability, example).code, capability), (capability, example)
                for path, item, parent, siblings in stated(schema, example):
                    seen.add(path)
                    field = '.'.join(path)
                    for value, valid in boundaries(item):
                        error = refusal(capability, changed(example, path, value))
                        assert accepted(error.code, capability) == valid, (field, value, str(error))
                        assert valid or (error.code in ('invalid_request', 'precondition_failed')
                                         and error.data['field'] == field), (field, value, error.data)
                    chosen = next((group['required'] for group in parent.get('alternatives', [])
                                   if set(group['required']) <= set(siblings)), [])
                    omitted = refusal(capability, changed(example, path, ABSENT))
                    paired = any(path[-1] in names and set(names) <= siblings.keys()
                                 for names in parent.get('together', ()))
                    required = bool(item.get('required')) or path[-1] in chosen or paired
                    assert (omitted.code == 'invalid_request') == required, field
                    unknown = refusal(capability, changed(example, (*path[:-1], 'unexpected'), 1))
                    assert unknown.code == 'invalid_request', field
                    assert unknown.data['field'] == '.'.join((*path[:-1], 'unexpected'))
            # A parameter added to a descriptor without an example here would be untested, so it fails.
            assert seen == set(declared(schema)), capability
        excluded = refusal('explore', {'resume_task_id': 'a' * 32, 'max_radius_m': 1})
        assert excluded.code == 'invalid_request' and excluded.data['field'] == 'max_radius_m'
        assert entries['explore']['schema']['excludes'] == {
            'resume_task_id': ['max_duration_sec', 'max_radius_m', 'region']}
        regional = refusal('explore', {'resume_task_id': 'a' * 32, 'region': {'x': 0, 'y': 0, 'radius_m': 1}})
        assert regional.code == 'invalid_request' and regional.data['field'] == 'region'
        # The region's radius is bounded by the same tracked limit as the motion bound.
        assert entries['explore']['schema']['properties']['region']['properties']['radius_m']['max'] == 3.0
        # Required fields apply to all requests. Each alternative declares its own required fields.
        navigate = entries['navigate']
        assert navigate['parameters'] == [
            'x', 'y', 'yaw', 'place', 'map_id', 'map_epoch', 'waypoint', 'deadline_unix_sec', 'max_travel_m', 'target',
        ]
        assert navigate['required_parameters'] == [] and navigate['defaults'] == {'yaw': 0.0}
        assert navigate['schema']['alternatives'] == [
            {'required': ['x', 'y'], 'optional': ['yaw']}, {'required': ['waypoint']}, {'required': ['target']},
            {'required': ['place', 'map_id', 'map_epoch']}]
        assert navigate['schema']['properties']['max_travel_m'] == {
            'type': 'number', 'unit': 'm', 'exclusive_min': 0.5, 'max': 10}
        assert navigate['schema']['properties']['deadline_unix_sec']['max_ahead_sec'] == 300
        assert navigate['schema']['resources'] == navigate['resources'] == ['base']
        assert navigate['schema']['preconditions'] == [
            {'condition': 'capability_enabled', 'switch': 'allow_navigation', 'satisfied': True},
            {'condition': 'action_server_ready', 'action': '/navigate_to_pose', 'satisfied': False}]
        assert not navigate['available'] and 'budget_exhausted' in navigate['schema']['reason_codes']
        assert entries['gripper']['schema']['preconditions'][0] == {
            'condition': 'capability_enabled', 'switch': 'allow_gripper', 'satisfied': False}
        assert manifest['refusals']['resource_busy'] == {'retryable': True, 'next_condition': 'wait_resource_free'}
        assert {'collision_stop', 'executor_paused'} <= set(manifest['reason_codes']['paused'])
        assert {'found', 'goal_rejected', 'outcome_unknown'} <= set(manifest['reason_codes']['terminal'])
    finally:
        for name, check in saved_checks.items():
            CAPABILITIES[name]['check'] = check
        gateway.destroy_node()
        context.try_shutdown()


def test_a_refusal_says_whether_retrying_helps_and_which_field_is_at_fault(robot):
    wait(lambda: robot.gateway._action_clients['navigate'].server_is_ready())
    fix, enable = {'retryable': False, 'next_condition': 'fix_request'}, {'retryable': False,
                                                                           'next_condition': 'enable_capability'}
    for capability, parameters, code, data in (
            ('navigate', {'x': 1, 'y': 0, 'max_travel_m': 11}, 'invalid_request', {**fix, 'field': 'max_travel_m'}),
            # No larger than the stopping reserve: it could only be canceled at once.
            ('navigate', {'x': 1, 'y': 0, 'max_travel_m': 0.5}, 'invalid_request', {**fix, 'field': 'max_travel_m'}),
            ('navigate', {'x': 1, 'y': 0, 'deadline_unix_sec': time.time() - 1}, 'precondition_failed',
             {**fix, 'field': 'deadline_unix_sec'}),
            ('navigate', {'x': 1, 'y': 0, 'max_travel_m': 2}, 'precondition_failed',
             {'retryable': True, 'next_condition': 'wait_odometry'}),
            ('navigate', {'target': {'point': {'x': 1}}}, 'invalid_request', {**fix, 'field': 'target.point.y'}),
            ('reach', {'named': 'home'}, 'capability_unavailable', enable),
            ('gripper', {'state': 'open'}, 'capability_unavailable', enable),
            ('fly', {}, 'invalid_request', {**fix, 'field': 'capability'})):
        reply = robot.api('validate', task_id='probe', capability=capability, parameters=parameters, owner='agent-a')
        assert (reply.error, reply.data) == (code, data), (capability, reply.detail)
    assert robot.submit().ok
    busy = robot.submit('second', 'navigate', {'x': 0, 'y': 0})
    assert busy.error == 'resource_busy'
    assert busy.data['retryable'] is True and busy.data['next_condition'] == 'wait_resource_free'
    # A request the service cannot even parse is still a structured refusal.
    malformed = robot.call(robot.api_clients['status'], TaskApi.Request(schema=2, request_json='{'))
    assert malformed.error == 'invalid_request' and json.loads(malformed.response_json) == fix


def occupancy(value, size=100, resolution=0.05):
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.resolution, grid.info.width, grid.info.height = resolution, size, size
    grid.info.origin.position.x = grid.info.origin.position.y = -size * resolution / 2
    grid.info.origin.orientation.w = 1.0
    grid.data = [value] * (size * size)
    return grid


def arrived(robot, task_id):
    """A target is an ordinary navigation: Nav2's result ends it, with the same evidence and reason."""
    robot.peers.finish = True
    wait(lambda: robot.status(task_id)['state'] == 'succeeded')
    view = robot.status(task_id)
    assert view['reason_code'] == 'succeeded' and view['effect']['kind'] == 'pose_reached'


def localize(robot, x=-1.0):
    """Keep a fresh map to base_footprint transform on the graph."""
    broadcaster = TransformBroadcaster(robot.peers)

    def send():
        transform = TransformStamped()
        transform.header.stamp = robot.peers.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = 'map', 'base_footprint'
        transform.transform.translation.x, transform.transform.rotation.w = x, 1.0
        broadcaster.sendTransform(transform)

    robot.peers.create_timer(0.05, send)


def test_an_exploration_region_needs_a_map_pose_within_reach_of_the_motion_bound(robot):
    robot.gateway._exploration_defaults = {'max_duration_sec': 60.0, 'max_radius_m': 3.0}
    region = {'x': -1.0, 'y': 0.5, 'radius_m': 1.0}

    def validate(parameters, **extra):
        return robot.api('validate', task_id='room', capability='explore', parameters=parameters, owner='agent-a',
                         **extra)

    unlocalized = validate({'region': region})
    assert (unlocalized.error, unlocalized.data) == ('precondition_failed', {
        'retryable': True, 'next_condition': 'needs_localization', 'field': 'region'})
    assert 'explore without a region first' in unlocalized.detail
    # Exploring around the start pose is what creates the map: it needs no pose in one.
    assert validate({}).ok and validate({'max_radius_m': 2}).ok
    localize(robot)
    wait(lambda: validate({'region': region}, frame='map').ok)
    request = validate({'region': region, 'revisit_known': True}).data['request']
    assert request['parameters']['region'] == region
    assert request['effective_parameters'] == {'max_duration_sec': 60.0, 'max_radius_m': 3.0, 'revisit_known': True,
                                               'resume_task_id': '', 'region': region}
    # The robot is at x = -1: this disk lies beyond the 3 m bound around it, less its stopping margin.
    far = validate({'region': {'x': 2.0, 'y': 0.0, 'radius_m': 1.0}})
    assert (far.error, far.data) == ('precondition_failed', {
        'retryable': True, 'next_condition': 'move_closer', 'field': 'region'})
    wide = validate({'region': {**region, 'radius_m': 3.5}})
    assert wide.error == 'invalid_request' and wide.data['field'] == 'region.radius_m'
    assert robot.journal_rows() == []


def test_navigation_accepts_only_the_top_level_pose(robot):
    wait(lambda: robot.gateway._action_clients['navigate'].server_is_ready())
    nested = robot.submit('nested', 'navigate', {'target': {'pose': {'x': 1, 'y': 2}}})
    assert nested.error == 'invalid_request' and robot.journal_rows() == []
    parameters = {'x': 1, 'y': 2, 'yaw': 0.5}
    reply = robot.submit('go', 'navigate', parameters)
    assert reply.ok, reply.detail
    assert reply.data['task']['parameters'] == parameters
    assert reply.data['task']['effective_parameters'] == {**parameters, 'max_duration_sec': 180.0}
    wait(lambda: len(robot.peers.requests) == 1)
    pose = robot.peers.requests[0].pose
    assert pose.header.frame_id == 'map' and (pose.pose.position.x, pose.pose.position.y) == (1.0, 2.0)
    assert 2 * math.atan2(pose.pose.orientation.z, pose.pose.orientation.w) == pytest.approx(0.5)
    arrived(robot, 'go')


def test_a_point_target_becomes_a_clear_standoff_pose_facing_it(robot):
    wait(lambda: robot.gateway._action_clients['navigate'].server_is_ready())
    target = {'target': {'point': {'x': 1.0, 'y': 0.0}, 'standoff_m': 0.6}}

    def validate():
        return robot.api('validate', task_id='near', capability='navigate', parameters=target, owner='agent-a')

    lost = validate()
    assert (lost.error, lost.data) == ('precondition_failed', {
        'retryable': True, 'next_condition': 'needs_localization', 'field': 'target.point'})
    localize(robot)
    wait(lambda: validate().data['next_condition'] == 'needs_map')
    maps = robot.peers.create_publisher(OccupancyGrid, '/map',
                                        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    wait(lambda: robot.capability_catalog()['capabilities'][0]['targets']['point']['available'])
    maps.publish(occupancy(-1))
    unmapped = validate()
    assert (unmapped.error, unmapped.data) == ('precondition_failed', {
        'retryable': True, 'next_condition': 'needs_map', 'field': 'target.point'})
    maps.publish(occupancy(100))
    wait(lambda: validate().data.get('next_condition') == 'change_standoff')
    blocked = validate()
    assert (blocked.error, blocked.data) == ('precondition_failed', {
        'retryable': False, 'next_condition': 'change_standoff', 'field': 'target.standoff_m'})
    assert robot.journal_rows() == [] and robot.peers.requests == []
    maps.publish(occupancy(0))
    wait(lambda: validate().ok)
    reply = robot.submit('near', 'navigate', target)
    assert reply.ok, reply.detail
    effective = reply.data['task']['effective_parameters']
    # The robot is west of the point, so it stops on the west side and faces east.
    assert (effective['x'], effective['y'], effective['yaw']) == pytest.approx((0.4, 0.0, 0.0), abs=1e-9)
    assert effective['resolved'] == {'target': 'point', 'point': [1.0, 0.0], 'standoff_m': 0.6, 'robot': [-1.0, 0.0]}
    assert effective['max_duration_sec'] == 180.0 and 'target' not in effective
    wait(lambda: len(robot.peers.requests) == 1)
    sent = robot.peers.requests[0].pose.pose
    assert (sent.position.x, sent.position.y) == pytest.approx((0.4, 0.0), abs=1e-9)
    assert sent.orientation.z == pytest.approx(0.0, abs=1e-9)
    arrived(robot, 'near')


def test_an_anchored_target_follows_its_anchor_into_the_current_map_revision(robot, tmp_path):
    wait(lambda: robot.gateway._action_clients['navigate'].server_is_ready())
    remembered = {'map_pose': {'x': 2.0, 'y': 0.0, 'yaw': 0.3}, 'site_ref': 'home', 'map_ref': 'm', 'revision': 'r'}

    def validate(anchored):
        return robot.api('validate', task_id='back', capability='navigate',
                         parameters={'target': {'anchored': anchored}}, owner='agent-a')

    absent = validate(remembered)
    assert (absent.error, absent.data) == ('precondition_failed', {
        'retryable': True, 'next_condition': 'wait_spatial_memory', 'field': 'target.anchored'})
    database = tmp_path / 'rtabmap.db'
    rtabmap_database(database)
    spatial = SpatialMemory(context=robot.context, parameter_overrides=[
        Parameter('database_path', value=str(tmp_path / 'spatial.db')),
        Parameter('rtabmap_database', value=str(database)), Parameter('site_ref', value='home'),
        Parameter('graph_topic', value='/test/mapGraph'), Parameter('info_topic', value='/test/info')])
    robot.extra_nodes.append(spatial)
    robot.executor.add_node(spatial)
    graphs = robot.peers.create_publisher(MapGraph, '/test/mapGraph', 1)
    revisions = []
    robot.client.create_subscription(String, '/robot/spatial/revision',
                                     lambda message: revisions.append(json.loads(message.data)),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    wait(lambda: graphs.get_subscription_count() == 1
         and robot.capability_catalog()['capabilities'][0]['targets']['anchored']['available'])
    unmapped = validate(remembered)
    assert unmapped.error == 'precondition_failed' and unmapped.data['next_condition'] == 'needs_map'
    now = robot.peers.get_clock().now().to_msg().sec
    graphs.publish(graph(now - 5))
    wait(lambda: revisions)
    first = revisions[-1]
    remembered = {**remembered, 'map_ref': first['map_ref'], 'revision': first['revision']}
    same = validate(remembered)
    assert same.ok, same.detail
    assert same.data['request']['effective_parameters']['y'] == pytest.approx(0.0, abs=1e-6)
    for change, code in (({'site_ref': 'office'}, 'site_mismatch'), ({'revision': 'never-seen'}, 'revision_unknown'),
                         ({'map_ref': 'another-map'}, 'revision_unknown')):
        refused = validate({**remembered, **change})
        assert refused.error == code and refused.data == {
            'retryable': False, 'next_condition': 'refresh_reference', 'field': 'target.anchored',
            'spatial_code': code}, refused.detail
    # The map is optimized: node 2, the pose's anchor, moves 0.2 m sideways and the pose follows it.
    graphs.publish(graph(now - 4, shift_y=0.1))
    wait(lambda: revisions[-1]['revision'] != first['revision'])
    reply = robot.submit('back', 'navigate', {'target': {'anchored': remembered}})
    assert reply.ok, reply.detail
    effective = reply.data['task']['effective_parameters']
    assert (effective['x'], effective['y'], effective['yaw']) == pytest.approx((2.0, 0.2, 0.3), abs=1e-6)
    assert effective['resolved']['target'] == 'anchored' and effective['resolved']['method'] == 'anchor'
    assert effective['resolved']['revision'] == revisions[-1]['revision']
    assert effective['resolved']['capture_revision'] == first['revision']
    assert effective['resolved']['shift_m'] == [pytest.approx(0.2, abs=1e-6)]
    wait(lambda: len(robot.peers.requests) == 1)
    assert robot.peers.requests[0].pose.pose.position.y == pytest.approx(0.2, abs=1e-6)
    arrived(robot, 'back')


CUP = 'c' * 32


def cup(**changes):
    """An object-map entry as /robot/objects/query documents it."""
    stamp = time.time()
    return {'object_id': CUP, 'label': 'cup', 'state': 'present', 'site_ref': 'home', 'map_ref': 'm',
            'revision': 'r2', 'position': {'x': 1.0, 'y': 0.0, 'z': 0.1}, 'bearings': [],
            'method': 'rgbd_surface', 'sigma_m': 0.09, 'qualified': True,
            'last_seen_unix_sec': stamp, 'metric_observation': {
                'id': 'a' * 64, 'stamp_unix_sec': stamp, 'model_sha256': 'b' * 64,
                'profile_revision': 'd' * 64, 'camera_id': 'front'}, **changes}


def object_answer(*entries, **changes):
    return {'schema': OBJECT_MAP_SCHEMA, 'site_ref': 'home', 'localized': True,
            'map': {'map_ref': 'm', 'revision': 'r2'}, 'verification': 'last_observed', 'truncated': False,
            'objects': list(entries), **changes}


def test_an_object_target_requires_a_recent_qualified_sighting_in_the_active_map(robot):
    wait(lambda: robot.gateway._action_clients['navigate'].server_is_ready())
    target = {'target': {'object': {'object_id': CUP, 'standoff_m': 0.6}}}

    def validate():
        return robot.api('validate', task_id='cup', capability='navigate', parameters=target, owner='agent-a')

    silent = validate()
    assert (silent.error, silent.data) == ('precondition_failed', {
        'retryable': True, 'next_condition': 'wait_object_map', 'field': 'target.object'})
    answer, asked, revised_on = [object_answer()], [], []

    def serve(request, response):
        asked.append(json.loads(request.request_json))
        if revised_on and len(asked) >= revised_on[0]:
            answer[0] = object_answer(cup(revision='r3'), map={'map_ref': 'm', 'revision': 'r3'})
        response.success, response.response_json = True, json.dumps(answer[0])
        return response

    robot.peers.create_service(QuerySpatial, '/robot/objects/query', serve)
    localize(robot)
    maps = robot.peers.create_publisher(OccupancyGrid, '/map',
                                        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    maps.publish(occupancy(0))
    wait(lambda: robot.capability_catalog()['capabilities'][0]['targets']['object']['available'])
    assert robot.capability_catalog()['objects']['available']
    again = {'retryable': True, 'next_condition': 'run_search', 'field': 'target.object'}
    stale = {'retryable': False, 'next_condition': 'refresh_reference', 'field': 'target.object'}
    broken = {'retryable': False, 'next_condition': 'fix_deployment', 'field': 'target.object'}
    for case, code, data in (
            (object_answer(cup(object_id='d' * 32)), 'not_found',
             {'retryable': False, 'next_condition': 'query_objects', 'field': 'target.object.object_id'}),
            (object_answer(cup(state='absent_at_last_place')), 'precondition_failed',
             {**again, 'object_state': 'absent_at_last_place'}),
            (object_answer(cup(state='unconfirmed')), 'precondition_failed', {**again, 'object_state': 'unconfirmed'}),
            (object_answer(cup(qualified=False, method='ray_octomap_hit')), 'precondition_failed',
             {**again, 'method': 'ray_octomap_hit'}),
            (object_answer(cup(metric_observation=None)), 'precondition_failed', {**again, 'method': 'rgbd_surface'}),
            (object_answer(cup(metric_observation={**cup()['metric_observation'], 'stamp_unix_sec': time.time() - 3600})),
             'precondition_failed', again),
            (object_answer(cup(position=None, method='bearing_only', sigma_m=None)), 'precondition_failed',
             {**again, 'method': 'bearing_only'}),
            (object_answer(cup(position=None, revision=None, position_unavailable_reason='revision_unknown')),
             'revision_unknown', {**stale, 'spatial_code': 'revision_unknown'}),
            (object_answer(cup(position=None, revision=None, position_unavailable_reason='anchor_unknown')),
             'precondition_failed', {**stale, 'spatial_code': 'anchor_unknown'}),
            (object_answer(cup(map_ref='another-map')), 'map_unaligned', stale),
            (object_answer(cup(revision='r1')), 'revision_unknown', stale),
            (object_answer(cup(), localized=False, map=None), 'precondition_failed',
             {'retryable': True, 'next_condition': 'needs_localization', 'field': 'target.object'}),
            # Uncertain by more than half the standoff: a wider standoff admits 0.4 m, nothing admits 2 m.
            (object_answer(cup(sigma_m=0.4)), 'precondition_failed',
             {'retryable': False, 'next_condition': 'change_standoff', 'field': 'target.object.standoff_m',
              'sigma_m': 0.4, 'max_sigma_m': 0.3}),
            (object_answer(cup(sigma_m=2.0)), 'precondition_failed', {**again, 'sigma_m': 2.0, 'max_sigma_m': 0.3}),
            (object_answer(cup(), schema='lekiwi.object_map/2'), 'precondition_failed', broken),
            (object_answer(cup(sigma_m='narrow')), 'precondition_failed', broken)):
        answer[0] = case
        refused = validate()
        assert (refused.error, refused.data) == (code, data), refused.detail
    assert robot.journal_rows() == [] and robot.peers.requests == []
    measured = cup()
    answer[0] = object_answer(cup(object_id='d' * 32), measured)
    reply = robot.submit('cup', 'navigate', target)
    assert reply.ok, reply.detail
    assert asked[-1] == {'object_id': CUP, 'limit': 1}
    effective = reply.data['task']['effective_parameters']
    # The same standoff pose as the point target at the entry's x, y.
    assert (effective['x'], effective['y'], effective['yaw']) == pytest.approx((0.4, 0.0, 0.0), abs=1e-9)
    assert effective['resolved'] == {
        'target': 'object', 'point': [1.0, 0.0], 'standoff_m': 0.6, 'robot': [-1.0, 0.0],
        'object_id': CUP, 'label': 'cup', 'state': 'present', 'method': 'rgbd_surface', 'sigma_m': 0.09,
        'qualified': True, 'last_seen_unix_sec': measured['last_seen_unix_sec'], 'site_ref': 'home',
        'map_ref': 'm', 'revision': 'r2',
        'verification': 'last_observed', 'metric_observation': measured['metric_observation']}
    assert effective['max_duration_sec'] == 180.0 and 'target' not in effective
    wait(lambda: len(robot.peers.requests) == 1)
    sent = robot.peers.requests[0].pose.pose
    assert (sent.position.x, sent.position.y) == pytest.approx((0.4, 0.0), abs=1e-9)
    arrived(robot, 'cup')

    # The admission resolves r2. The dispatch query sees r3 before a goal can reach Nav2.
    answer[0] = object_answer(measured)
    revised_on.append(len(asked) + 2)
    assert robot.submit('cup-after-loop-closure', 'navigate', target).ok
    wait(lambda: robot.status('cup-after-loop-closure')['state'] == 'failed')
    assert len(robot.peers.requests) == 1
