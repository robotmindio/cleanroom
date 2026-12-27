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

def test_rmf_uses_the_original_booking_for_submission_status_and_cancel():
    import json
    from types import SimpleNamespace
    from unittest.mock import Mock

    from rmf_task_msgs.msg import ApiResponse
    from rclpy.task import Future

    from lekiwi_rmf.rmf_navigation import RmfNavigation
    from lekiwi_rmf.srv import GetRmfTask

    node, publisher = Mock(), Mock()
    publisher.get_subscription_count.return_value = 2
    node.create_publisher.return_value = publisher
    node.create_client.return_value.service_is_ready.return_value = True
    rmf = RmfNavigation(node, CONFIG / 'fleet_config.yaml')
    booking = 'lekiwi-' + 'a' * 32
    assert rmf.submit(booking, 'workcell', 'openfactory/graphene')
    request, = publisher.publish.call_args.args
    assert request.request_id == booking
    assert json.loads(request.json_msg) == {
        'type': 'robot_task_request', 'fleet': 'lekiwi', 'robot': 'lekiwi_1',
        'request': {'category': 'patrol', 'description': {'places': ['workcell'], 'rounds': 1},
                    'requester': 'openfactory/graphene'},
    }
    reply = ApiResponse(type=ApiResponse.TYPE_RESPONDING, request_id=booking)
    reply.json_msg = json.dumps({'success': True, 'state': {'booking': {'id': 'foreign'}}})
    rmf._response(reply)
    assert rmf.submission(booking) is None
    reply.json_msg = json.dumps({
        'success': True,
        'state': {'booking': {'id': booking}, 'assigned_to': {'group': 'lekiwi', 'name': 'lekiwi_1'}},
    })
    rmf._response(reply)
    assert rmf.submission(booking) is True

    receipt = Future()
    node.create_client.return_value.call_async.return_value = receipt
    assert rmf.state(booking, 10.0) is None
    request, = node.create_client.return_value.call_async.call_args.args
    assert isinstance(request, GetRmfTask.Request) and request.task_id == booking
    receipt.set_result(SimpleNamespace(state='succeeded'))
    assert rmf.state(booking, 10.1) == 'succeeded'

    cancel = rmf.cancel(booking)
    request, = publisher.publish.call_args.args
    assert json.loads(request.json_msg) == {'type': 'cancel_task_request', 'task_id': booking}
    rmf._response(ApiResponse(type=ApiResponse.TYPE_RESPONDING, request_id=request.request_id,
                              json_msg='{"success":true}'))
    assert cancel.result().success
    assert rmf.state(booking, 10.2) == 'succeeded'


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
