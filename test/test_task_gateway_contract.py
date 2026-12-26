"""Authority, waypoint and capture contract checks that need no live robot."""

import math
from pathlib import Path

import pytest

from lekiwi_rmf.authority_policy import AuthorityPolicy
from lekiwi_rmf.rmf_navigation import load_waypoints, name_for_pose
from lekiwi_rmf.task_capabilities import CAPABILITIES, task_values
from lekiwi_rmf.task_gateway import TaskGateway
from lekiwi_rmf.task_journal import CAPABILITY_RESOURCES, Refused

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def test_policy_limits_production_without_touching_fiber_or_agi():
    policy = AuthorityPolicy.load(CONFIG / 'authority_policy.yaml')

    assert policy.allows('openfactory/graphene/exec_1', 'navigate')
    assert policy.allows('openfactory/graphene/exec_1', 'capture')
    assert not policy.allows('openfactory/graphene/exec_1', 'explore')
    assert not policy.allows('openfactory/graphene/exec_1', 'search')
    assert policy.allows('fiber/workflow_1', 'explore')
    assert policy.allows('agi/session_1', 'search')
    assert policy.allows('operator/alice', 'gripper')
    # An unlisted integration keeps its existing reach; only named classes are limited.
    assert policy.allows('test/worker', 'explore')


def test_missing_policy_allows_everything():
    assert AuthorityPolicy.load('').allows('openfactory/x', 'explore')
    assert AuthorityPolicy.load('/nonexistent/authority.yaml').allows('openfactory/x', 'explore')


def test_malformed_policy_refuses_startup(tmp_path):
    bad = tmp_path / 'authority.yaml'
    bad.write_text('classes: {openfactory: {capabilities: [fly]}}')

    with pytest.raises(ValueError, match='unknown capability'):
        AuthorityPolicy.load(bad)


def test_nav_graph_waypoints_by_name_and_exact_pose():
    waypoints = load_waypoints(CONFIG.parent / 'maps' / 'nav_graph.yaml')

    assert waypoints['workcell'] == (3.0, 1.0)
    assert name_for_pose(waypoints, 3.0, 1.0) == 'workcell'
    assert name_for_pose(waypoints, 3.0 + 1e-3, 1.0) is None


def test_capture_holds_base_and_perception_and_never_an_action():
    assert CAPABILITY_RESOURCES['capture'] == ('base', 'perception_query')
    assert CAPABILITIES['capture']['native'] is True
    assert 'action' not in CAPABILITIES['capture']
    assert task_values('capture', '{}') == {}


def test_capture_refuses_a_label_that_is_a_path():
    with pytest.raises(ValueError):
        task_values('capture', '{"label": "../../etc/passwd"}')


def test_every_capability_is_in_the_authority_vocabulary():
    from lekiwi_rmf.authority_policy import CAPABILITIES as VOCABULARY

    assert set(CAPABILITIES) == set(VOCABULARY)


def test_waypoint_pose_requires_no_tolerance_in_the_contract():
    waypoints = {'bench': (0.0, 0.0)}
    assert name_for_pose(waypoints, math.copysign(0.0, -1.0), 0.0) == 'bench'

def test_rmf_submits_a_station_task_and_follows_its_summary():
    from rmf_task_msgs.msg import TaskSummary, TaskType
    from rmf_task_msgs.srv import CancelTask, SubmitTask
    from lekiwi_rmf.rmf_navigation import RmfNavigation

    class Future:
        def __init__(self, value):
            self._value = value

        def done(self):
            return True

        def result(self):
            return self._value

    class Client:
        def __init__(self, srv_type, response):
            self.srv_type, self.response, self.requests = srv_type, response, []

        def service_is_ready(self):
            return True

        def call_async(self, request):
            self.requests.append(request)
            return Future(self.response)

        def remove_pending_request(self, _future):
            raise AssertionError('a completed call must not be cancelled')

    class FakeNode:
        def __init__(self, clients):
            self.clients = clients
            self.subscription = None

        def create_client(self, srv_type, _name):
            return self.clients[srv_type]

        def create_subscription(self, _type, _topic, callback, _qos):
            self.subscription = callback

    submit_response = SubmitTask.Response(success=True, task_id='rmf-1', message='queued')
    cancel_response = CancelTask.Response(success=True, message='canceled')
    clients = {SubmitTask: Client(SubmitTask, submit_response), CancelTask: Client(CancelTask, cancel_response)}
    node = FakeNode(clients)
    rmf = RmfNavigation(node)

    reply = rmf.submit('workcell', 'openfactory/graphene').result()
    assert (reply.success, reply.task_id) == (True, 'rmf-1')
    request = clients[SubmitTask].requests[0]
    assert request.requester == 'openfactory/graphene'
    assert request.description.task_type.type == TaskType.TYPE_STATION
    assert request.description.station.place_name == 'workcell'

    assert rmf.state('rmf-1') is None
    summary = TaskSummary()
    summary.task_id = 'rmf-1'
    summary.state = TaskSummary.STATE_COMPLETED
    node.subscription(summary)
    assert rmf.state('rmf-1') is None
    summary.task_profile.task_id = 'rmf-1'
    summary.task_id = 'other-task'
    node.subscription(summary)
    assert rmf.state('rmf-1') is None
    summary.task_id = ''
    node.subscription(summary)
    assert rmf.state('rmf-1') == 'succeeded'
    assert rmf.cancel('rmf-1', 'operator/alice').result().success is True
    assert clients[CancelTask].requests[0].task_id == 'rmf-1'


def test_gateway_denies_explore_to_a_production_owner(tmp_path):
    import rclpy
    from rclpy.context import Context
    from rclpy.parameter import Parameter


    context = Context()
    rclpy.init(context=context)
    gateway = TaskGateway(context=context, parameter_overrides=[
        Parameter('database_path', value=str(tmp_path / 'tasks.sqlite3')),
        Parameter('authority_policy_file', value=str(CONFIG / 'authority_policy.yaml'))])
    try:
        with pytest.raises(Refused) as denied:
            gateway._api_validate({'task_id': 'a', 'capability': 'explore', 'parameters': {},
                                   'owner': 'openfactory/graphene'})
        assert denied.value.code == 'authority_denied'

        # capture is allowed by policy; with no camera the refusal is about the camera, not authority.
        with pytest.raises(Refused) as camera:
            gateway._api_validate({'task_id': 'b', 'capability': 'capture', 'parameters': {},
                                   'owner': 'openfactory/graphene'})
        assert camera.value.code == 'precondition_failed'
    finally:
        gateway.destroy_node()
        context.try_shutdown()
