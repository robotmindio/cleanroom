#!/usr/bin/env python3
"""Egress telemetry and TaskApi request/reply for one robot.

Runs on the cleanroom compute machine, in the robot's DDS domain. It is not a
commander: it translates allowlisted ROS state to MQTT and forwards
``command/task/*`` requests to the local TaskApi services. Nothing here
publishes motion, and no DDS traffic from the cluster is admitted.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
import threading
import time
from typing import Any

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from nav2_msgs.msg import CollisionMonitorState
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from lekiwi_rmf.srv import TaskApi
from lekiwi_rmf.task_journal import TASK_API, TASK_API_SCHEMA

try:
    import paho.mqtt.client as mqtt
except ImportError:  # pragma: no cover - a missing dependency is a deployment error
    mqtt = None

SCHEMA = 'lekiwi.telemetry/1'
TASK_REPLY_TIMEOUT_SEC = 10.0
MOVING_MPS = 0.02


def envelope(value: Any, unit: str | None = None, frame: str | None = None,
             quality: str = 'good', stamp_ns: int = 0, seq: int = 0,
             source: str = 'real') -> dict[str, Any]:
    """The one payload shape every OpenFactory sensor reads through ``value``."""
    return {
        'schema': SCHEMA,
        'value': value,
        'unit': unit,
        'frame': frame,
        'timestamp': datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
        'stamp_ns': int(stamp_ns),
        'seq': int(seq),
        'quality': quality,
        'source': source,
    }


def _stamp_ns(message: Any) -> int:
    stamp = getattr(getattr(message, 'header', None), 'stamp', None)
    if stamp is None:
        return 0
    return int(stamp.sec) * 10**9 + int(stamp.nanosec)


def _json_text(text: str) -> Any:
    try:
        return json.loads(text)
    except (TypeError, ValueError):
        return text


def ready(health: bool, base_permitted: bool | None) -> bool:
    """Permission must be a fresh supervisor ``true``; unknown is not permission."""
    return bool(health and base_permitted is True)


class TelemetryBridge(Node):
    def __init__(self, **kwargs: Any) -> None:
        super().__init__('telemetry_bridge', **kwargs)
        self.declare_parameter('mqtt_host', 'localhost')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('topic_prefix', '')
        self.declare_parameter('qos', 1)
        self.declare_parameter('tls', False)
        self.declare_parameter('tls_ca', '')
        self.declare_parameter('tls_cert', '')
        self.declare_parameter('tls_key', '')
        self.declare_parameter('publish_rate_hz', 5.0)
        self.declare_parameter('stale_timeout_sec', 3.0)
        self.declare_parameter('battery_topic', '')
        self.declare_parameter('charging_topic', '')
        # Simulation must not claim to be a real robot's telemetry.
        self.declare_parameter('source', 'real')

        self._source = str(self.get_parameter('source').value)
        if self._source not in ('real', 'sim'):
            raise ValueError("source must be 'real' or 'sim'")

        self._prefix = str(self.get_parameter('topic_prefix').value).rstrip('/')
        if not self._prefix:
            raise ValueError('telemetry_bridge requires topic_prefix')
        self._qos = int(self.get_parameter('qos').value)
        self._stale = float(self.get_parameter('stale_timeout_sec').value)
        self._seq = 0
        self._odom: Odometry | None = None
        self._odom_at = 0.0
        self._battery_at = 0.0
        self._charging_at = 0.0
        self._supervisor: dict[str, Any] = {}
        self._base_permitted: bool | None = None
        self._base_permitted_at = 0.0
        self._arm_permitted: bool | None = None
        self._obstacle = False
        self._task: dict[str, Any] = {}
        self._resources_snapshot = None
        self._health = True
        self._client = None
        self._service_clients: dict[str, Any] = {}
        self._pending: dict[Any, tuple[str, str, float]] = {}
        self._pending_lock = threading.Lock()

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/odom', self._on_odom, 1)
        self.create_subscription(String, '/safety/supervisor_state', self._on_supervisor, latched)
        self.create_subscription(Bool, '/safety/base_motion_permitted', self._on_base, latched)
        self.create_subscription(Bool, '/safety/arm_motion_permitted', self._on_arm, latched)
        self.create_subscription(String, '/robot/resources', self._on_resources, latched)
        self.create_subscription(String, '/robot/tasks/events', self._on_task, latched)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diagnostics, 10)
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state', self._on_obstacle, 1)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        battery_topic = str(self.get_parameter('battery_topic').value)
        if battery_topic:
            self.create_subscription(BatteryState, battery_topic, self._on_battery, latched)
        charging_topic = str(self.get_parameter('charging_topic').value)
        if charging_topic:
            self.create_subscription(Bool, charging_topic, self._on_charging, latched)

        for name, service in TASK_API.items():
            self._service_clients[name] = self.create_client(TaskApi, service)
        self._connect()
        rate = max(0.2, float(self.get_parameter('publish_rate_hz').value))
        self.create_timer(1.0 / rate, self._publish_state)
        self.create_timer(5.0, self._publish_unavailable)
        self.create_timer(5.0, self._reconnect)
        self.create_timer(0.2, self._expire_requests, clock=Clock(clock_type=ClockType.STEADY_TIME))

    # --- MQTT ---

    def _connect(self) -> None:
        if mqtt is None:
            self.get_logger().error('paho-mqtt is not installed; telemetry disabled')
            return
        host = str(self.get_parameter('mqtt_host').value)
        port = int(self.get_parameter('mqtt_port').value)
        try:
            client = mqtt.Client(client_id=f'telemetry-bridge-{self.get_name()}')
            if bool(self.get_parameter('tls').value):
                client.tls_set(
                    ca_certs=str(self.get_parameter('tls_ca').value) or None,
                    certfile=str(self.get_parameter('tls_cert').value) or None,
                    keyfile=str(self.get_parameter('tls_key').value) or None,
                )
            client.on_connect = self._on_connect
            client.on_message = self._on_message
            client.connect(host, port, keepalive=30)
            client.loop_start()
        except Exception as error:  # noqa: BLE001 - the robot keeps working without the bridge
            self.get_logger().warning(f'MQTT broker unavailable: {error}')
            self._health = False
            return
        self._client = client

    def _reconnect(self) -> None:
        if self._client is None:
            self._connect()

    def _on_connect(self, client: Any, _userdata: Any, _flags: Any, reason: Any, _props: Any = None) -> None:
        if getattr(reason, 'value', reason) != 0:
            self.get_logger().warning(f'MQTT connect refused: {reason}')
            self._health = False
            return
        self._health = True
        client.subscribe(f'{self._prefix}/command/task/+', qos=1)

    def _on_message(self, _client: Any, _userdata: Any, message: Any) -> None:
        suffix = str(message.topic)[len(self._prefix) + 1:]
        if not suffix.startswith('command/task/'):
            return
        op = suffix.rsplit('/', 1)[-1]
        try:
            request = json.loads(message.payload.decode())
        except (UnicodeDecodeError, json.JSONDecodeError, RecursionError):
            self._reply(op, '', {'ok': False, 'error': 'invalid_request', 'detail': 'payload is not JSON'})
            return
        if not isinstance(request, dict) or not isinstance(request.get('id'), str):
            self._reply(op, '', {'ok': False, 'error': 'invalid_request', 'detail': 'request needs an id'})
            return
        if op not in self._service_clients:
            self._reply(op, request['id'], {'ok': False, 'error': 'invalid_request', 'detail': f'unsupported {op}'})
            return
        client = self._service_clients[op]
        if not client.service_is_ready():
            self._reply(op, request['id'], {'ok': False, 'error': 'unavailable', 'detail': f'TaskApi {op} is not ready'})
            return
        identifier = request['id']
        try:
            body = json.dumps(request.get('request', {}), allow_nan=False)
        except (ValueError, TypeError, RecursionError):
            self._reply(op, identifier, {'ok': False, 'error': 'invalid_request', 'detail': 'request is not finite JSON'})
            return
        try:
            future = client.call_async(TaskApi.Request(schema=TASK_API_SCHEMA, request_json=body))
        except RuntimeError as error:
            self.get_logger().warning(f'TaskApi {op} delivery could not be confirmed: {error}')
            self._reply(op, identifier, {'ok': False, 'error': 'unavailable', 'detail': 'TaskApi delivery unconfirmed'})
            return
        with self._pending_lock:
            self._pending[future] = (op, identifier, time.monotonic() + TASK_REPLY_TIMEOUT_SEC)
        future.add_done_callback(self._answered)

    def _answered(self, future: Any) -> None:
        with self._pending_lock:
            request = self._pending.pop(future, None)
        if request is None:
            return
        op, identifier, _ = request
        try:
            response = future.result()
            payload = {'ok': bool(response.ok), 'schema': int(response.schema), 'error': response.error,
                       'detail': response.detail, 'response': _json_text(response.response_json)}
        except Exception as error:  # noqa: BLE001 - a lost reply is a failed request
            payload = {'ok': False, 'error': 'unavailable', 'detail': str(error)}
        self._reply(op, identifier, payload)

    def _expire_requests(self) -> None:
        with self._pending_lock:
            now = time.monotonic()
            expired = [(future, op, identifier) for future, (op, identifier, deadline) in self._pending.items()
                       if now >= deadline]
            for future, _, _ in expired:
                self._pending.pop(future)
        for future, op, identifier in expired:
            self._service_clients[op].remove_pending_request(future)
            future.cancel()
            self._reply(op, identifier, {'ok': False, 'error': 'unavailable',
                                         'detail': 'TaskApi reply timed out; request outcome unconfirmed'})

    def _reply(self, op: str, identifier: str, payload: dict[str, Any]) -> None:
        if self._client is None or not identifier:
            return
        self._client.publish(
            f'{self._prefix}/command/task/reply/{identifier}',
            json.dumps({'id': identifier, 'op': op, **payload}, allow_nan=False),
            qos=1,
        )

    def _publish(self, suffix: str, value: Any, unit: str | None = None, frame: str | None = None,
                 quality: str = 'good', stamp_ns: int = 0, retain: bool = False) -> None:
        if self._client is None:
            return
        self._seq += 1
        self._client.publish(
            f'{self._prefix}/{suffix}',
            json.dumps(envelope(value, unit, frame, quality, stamp_ns, self._seq, self._source),
                       allow_nan=False),
            qos=self._qos, retain=retain,
        )

    # --- ROS callbacks ---

    def _on_odom(self, message: Odometry) -> None:
        self._odom = message
        self._odom_at = time.monotonic()

    def _on_supervisor(self, message: String) -> None:
        value = _json_text(message.data)
        self._supervisor = value if isinstance(value, dict) else {'state': value}
        stamp = self.get_clock().now().nanoseconds
        self._publish('state/safety', self._safety(), stamp_ns=stamp, retain=True)
        # Scalar view for equipment entries that declare a string sensor.
        self._publish('state/safety/state', str(self._supervisor.get('state') or 'unknown'), retain=True)

    def _on_base(self, message: Bool) -> None:
        self._base_permitted = bool(message.data)
        self._base_permitted_at = time.monotonic()
        self._publish('state/safety', self._safety(), stamp_ns=self.get_clock().now().nanoseconds, retain=True)

    def _on_obstacle(self, message: CollisionMonitorState) -> None:
        self._obstacle = message.action_type == CollisionMonitorState.STOP
        self._publish('state/obstacle', self._obstacle, unit='bool', stamp_ns=self.get_clock().now().nanoseconds)

    def _on_arm(self, message: Bool) -> None:
        self._arm_permitted = bool(message.data)
        self._publish('state/arm', {'permitted': self._arm_permitted}, retain=True)

    def _on_battery(self, message: BatteryState) -> None:
        stamp = _stamp_ns(message)
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        valid = message.present and stamp > 0 and 0 <= age <= self._stale and 0 <= message.percentage <= 1
        self._battery_at = time.monotonic() if valid else 0.0
        self._publish('state/battery', float(message.percentage) * 100 if valid else None, unit='%',
                      quality='good' if valid else 'unavailable', stamp_ns=stamp, retain=True)

    def _on_charging(self, message: Bool) -> None:
        self._charging_at = time.monotonic()
        self._publish('state/charging', bool(message.data), unit='bool', stamp_ns=self.get_clock().now().nanoseconds,
                      retain=True)

    def _on_resources(self, message: String) -> None:
        if message.data == self._resources_snapshot:
            return
        self._resources_snapshot = message.data
        value = _json_text(message.data)
        self._publish('state/resources', value, retain=True)
        if isinstance(value, dict):
            self._publish('state/owner', {'base_authority': value.get('base_authority'),
                                          'base_owner': value.get('base_owner')}, retain=True)
            # Scalar view for equipment entries that declare a string sensor.
            self._publish('state/owner/base_owner', value.get('base_owner'), retain=True)

    def _on_task(self, message: String) -> None:
        value = _json_text(message.data)
        if not isinstance(value, dict):
            return
        task = {'task_id': value.get('id', ''), 'capability': value.get('capability'),
                'state': value.get('state'), 'owner': value.get('owner'),
                'generation': value.get('generation'), 'detail': value.get('detail')}
        if task != self._task:
            self._task = task
            self._publish('state/task', task, retain=True)
            # Scalar view for equipment entries that declare a string sensor.
            self._publish('state/task/state', task['state'], retain=True)
        self._publish('task/events', value)

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        statuses = [{'name': status.name, 'level': int(status.level), 'message': status.message} for status in message.status]
        self._publish('diagnostics', statuses)
        errors = [status for status in statuses if status['level'] >= 2]
        self._publish('state/error', len(errors), unit='count')
        if errors:
            self._publish('alarm', {'level': max(status['level'] for status in errors),
                                    'names': [status['name'] for status in errors]}, retain=True)

    def _on_joints(self, message: JointState) -> None:
        positions = {name: float(position) for name, position in zip(message.name, message.position)}
        self._publish('state/arm', {'positions': positions, 'permitted': self._arm_permitted},
                      stamp_ns=_stamp_ns(message))

    # --- state ---

    def _safety(self) -> dict[str, Any]:
        return {**self._supervisor, 'base_motion_permitted': self._base_permitted,
                'arm_motion_permitted': self._arm_permitted, 'obstacle': self._obstacle,
                'bridge_connected': self._health}

    def _pose(self) -> tuple[float, float, float, str, str, int]:
        try:
            transform = self._tf.lookup_transform('map', 'base_footprint', self.get_clock().now())
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            yaw = math.atan2(2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                             1.0 - 2.0 * (rotation.y**2 + rotation.z**2))
            stamp = int(transform.header.stamp.sec) * 10**9 + int(transform.header.stamp.nanosec)
            return translation.x, translation.y, yaw, 'map', 'good', stamp
        except TransformException:
            pass
        if self._odom is not None and time.monotonic() - self._odom_at <= self._stale:
            pose = self._odom.pose.pose
            yaw = math.atan2(2.0 * (pose.orientation.w * pose.orientation.z + pose.orientation.x * pose.orientation.y),
                             1.0 - 2.0 * (pose.orientation.y**2 + pose.orientation.z**2))
            return pose.position.x, pose.position.y, yaw, 'odom', 'degraded', _stamp_ns(self._odom)
        return 0.0, 0.0, 0.0, 'odom', 'unavailable', 0

    def _publish_state(self) -> None:
        x, y, yaw, frame, quality, stamp = self._pose()
        self._publish('state/pose/x', x, unit='m', frame=frame, quality=quality, stamp_ns=stamp)
        self._publish('state/pose/y', y, unit='m', frame=frame, quality=quality, stamp_ns=stamp)
        # The base is planar: z is a real zero, not a missing sample.
        self._publish('state/pose/z', 0.0, unit='m', frame=frame, quality=quality, stamp_ns=stamp)
        self._publish('state/pose/theta', yaw, unit='rad', frame=frame, quality=quality, stamp_ns=stamp)
        moving = False
        if self._odom is not None and time.monotonic() - self._odom_at <= self._stale:
            twist = self._odom.twist.twist
            speed = math.hypot(twist.linear.x, twist.linear.y)
            moving = speed > MOVING_MPS
            self._publish('state/velocity', {'linear_mps': speed, 'angular_radps': twist.angular.z},
                          frame='base_footprint', stamp_ns=_stamp_ns(self._odom))
        else:
            self._publish('state/velocity', {'linear_mps': 0.0, 'angular_radps': 0.0},
                          frame='base_footprint', quality='unavailable')
        self._publish('state/moving', moving, unit='bool')
        if self._base_permitted is not None and time.monotonic() - self._base_permitted_at > self._stale:
            self._base_permitted = None
            self._publish('state/safety', self._safety(), retain=True)
        # Unknown permission is not permission: only a fresh supervisor "true" is ready.
        self._publish('state/ready', ready(self._health, self._base_permitted), unit='bool')
        self._publish('state/health', {'connected': self._health, 'pose_quality': quality})

    def _publish_unavailable(self) -> None:
        # No BMS or charging interface is fitted: state this, never a fabricated 100%.
        now = time.monotonic()
        if now - self._battery_at > self._stale:
            self._publish('state/battery', None, unit='%', quality='unavailable', retain=True)
        if now - self._charging_at > self._stale:
            self._publish('state/charging', None, unit='bool', quality='unavailable', retain=True)

    def destroy_node(self):
        if self._client is not None:
            try:
                self._client.loop_stop()
                self._client.disconnect()
            except Exception:  # noqa: BLE001
                pass
            self._client = None
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    import rclpy

    rclpy.init(args=args)
    node = TelemetryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
