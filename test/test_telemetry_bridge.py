"""Telemetry envelope and request routing, without a broker or a live robot."""

import json
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from lekiwi_rmf.task_journal import TASK_API, TASK_API_SCHEMA
from lekiwi_rmf.telemetry_bridge import SCHEMA, TelemetryBridge, envelope, _json_text


def test_envelope_carries_the_contract_fields_and_provenance():
    payload = envelope(0.42, unit='m', frame='map', quality='degraded', stamp_ns=123, seq=7)

    assert payload['schema'] == SCHEMA
    assert payload['value'] == 0.42
    assert payload['unit'] == 'm'
    assert payload['frame'] == 'map'
    assert payload['quality'] == 'degraded'
    assert payload['source'] == 'real'
    assert payload['stamp_ns'] == 123
    assert payload['seq'] == 7
    assert payload['timestamp'].endswith('+00:00')


def test_missing_battery_is_explicitly_unavailable_not_a_number():
    payload = envelope(None, unit='%', quality='unavailable')

    assert payload['value'] is None
    assert payload['quality'] == 'unavailable'


def test_request_routing_covers_the_negotiated_api_only():
    assert TASK_API == {
        name: f'/robot/tasks/v2/{name}'
        for name in ('validate', 'submit', 'status', 'events', 'cancel', 'transfer', 'compensate', 'verify_place')
    }
    assert 'motion' not in TASK_API


def test_timed_out_submit_drops_the_pending_transport_without_claiming_an_outcome(monkeypatch):
    monkeypatch.setattr('lekiwi_rmf.telemetry_bridge.time.monotonic', lambda: 20.0)
    service = Mock()
    bridge = SimpleNamespace(_prefix='robot', _service_clients={'submit': service}, _reply=Mock(),
                             _pending={}, _pending_lock=threading.Lock())
    bridge._answered = lambda future: TelemetryBridge._answered(bridge, future)
    message = SimpleNamespace(topic='robot/command/task/submit', payload=b'{"id":"req","request":{"task_id":"t1"}}')
    TelemetryBridge._on_message(bridge, None, None, message)
    request, = service.call_async.call_args.args
    assert request.schema == TASK_API_SCHEMA and json.loads(request.request_json) == {'task_id': 't1'}
    future = service.call_async.return_value
    assert future in bridge._pending
    monkeypatch.setattr('lekiwi_rmf.telemetry_bridge.time.monotonic', lambda: 31.0)
    TelemetryBridge._expire_requests(bridge)
    assert not bridge._pending
    service.remove_pending_request.assert_called_once_with(future)
    future.cancel.assert_called_once_with()
    TelemetryBridge._answered(bridge, future)
    bridge._reply.assert_called_once_with('submit', 'req', {'ok': False, 'error': 'unavailable',
        'detail': 'TaskApi reply timed out; request outcome unconfirmed'})


def test_json_text_keeps_text_that_is_not_json():
    assert _json_text(json.dumps({'state': 'ok'})) == {'state': 'ok'}
    assert _json_text('unavailable') == 'unavailable'


def test_envelope_refuses_nan_values():
    with pytest.raises(ValueError):
        json.dumps(envelope(float('nan')), allow_nan=False)

def test_envelope_can_state_simulated_provenance():
    assert envelope(1.0, source='sim')['source'] == 'sim'


def test_unknown_permission_is_not_ready():
    from lekiwi_rmf.telemetry_bridge import ready

    assert not ready(True, None)
    assert not ready(True, False)
    assert ready(True, True)
    assert not ready(False, True)


def test_bridge_publishes_scalar_views_and_a_planar_z(monkeypatch):
    import rclpy
    from rclpy.context import Context
    from rclpy.parameter import Parameter
    from std_msgs.msg import Bool, String

    monkeypatch.setattr(TelemetryBridge, '_connect', lambda self: None)

    class Capture:
        def __init__(self):
            self.messages = []

        def publish(self, topic, payload, qos=0, retain=False):
            self.messages.append((topic, json.loads(payload), retain))

    context = Context()
    rclpy.init(context=context)
    node = TelemetryBridge(context=context, parameter_overrides=[
        Parameter('topic_prefix', value='robot'),
        Parameter('source', value='sim'),
    ])
    try:
        node._client = Capture()
        node._on_supervisor(String(data='armed'))
        node._on_resources(String(data=json.dumps({'base_authority': 'gateway', 'base_owner': 'gateway'})))
        node._on_task(String(data=json.dumps({'id': 't1', 'state': 'running', 'capability': 'navigate'})))
        node._on_task(String(data=json.dumps({'id': 't1', 'state': 'unknown', 'capability': 'navigate'})))
        node._publish_state()
        node._on_base(Bool(data=True))
        node._publish_state()

        by_topic = {topic: payload for topic, payload, _ in node._client.messages}

        assert by_topic['robot/state/safety/state']['value'] == 'armed'
        assert by_topic['robot/state/owner/base_owner']['value'] == 'gateway'
        assert by_topic['robot/state/task/state']['value'] == 'unknown'
        assert by_topic['robot/state/pose/z']['value'] == 0.0
        # Still a dict for the TaskApi transport, and provenance is not "real" in sim.
        assert by_topic['robot/state/safety']['value']['base_motion_permitted'] is True
        assert by_topic['robot/state/pose/x']['source'] == 'sim'
    finally:
        node.destroy_node()
        context.try_shutdown()
