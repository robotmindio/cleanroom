#!/usr/bin/env python3
"""Durable admission and observation of existing ROS actions; never a motion controller."""

import json
import hashlib
import math
from pathlib import Path
import re
from queue import Empty, SimpleQueue
import time
import uuid

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.msg import CollisionMonitorState
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID
import yaml

from lekiwi_rmf.arm_start_guard import ARM_SCOPE_STOP, ARM_START_ACK
from lekiwi_rmf.authority_policy import AuthorityPolicy
from lekiwi_rmf.execution_stop import CONTROLLER_ACTION, stop_service
from lekiwi_rmf.exploration import load_navigation_footprint, map_geometry
from lekiwi_rmf.exploration_owner_guard import owned_goal_id
from lekiwi_rmf.latency_budget import LatencyBudget
from lekiwi_rmf.srv import (
    ApplyPerceptionProfile, GetExecutionStop, QuerySpatial, SetPerceptionQuery, TaskApi,
)
from lekiwi_rmf.perception_query import limits as query_limits
from lekiwi_rmf.task_capabilities import (
    CAPABILITIES,
    FINAL_JOINT_GROUPS,
    GRIPPER_STATES,
    MOTION_SERVICE,
    OBJECTS_SERVICE,
    PAUSE_CODES,
    SEARCH_LIMITS,
    SPATIAL_SERVICE,
    SRDF,
    STOP_UNCONFIRMED_CODES,
    TASK_PARAMETER_BYTES,
    TERMINAL_CODES,
    TRAVEL_STOP_RESERVE_M,
    UNKNOWN_CODES,
    check_object,
    measured_final_joints,
    reason_code,
    task_goal,
    task_values,
)
from lekiwi_rmf.task_capture import TaskCapture
from lekiwi_rmf.task_journal import (
    CANCEL_REASONS, CAPABILITY_RESOURCES, REFUSALS, TASK_API, TASK_API_SCHEMA, TERMINAL, Refused, TaskJournal,
)
from lekiwi_rmf.navigation_pause import NavigationPause
from lekiwi_rmf.navigation_targets import (
    DEFAULT_STANDOFF_M, OBJECT_MAP_SCHEMA, NoStandoff, approach_pose,
    object_standoff_target,
)
from lekiwi_rmf.navigation_observer import CHILD_ACTIONS, NavigationObserver, server_instance
from lekiwi_rmf.navigation_distance import NavigationDistance
from lekiwi_rmf.rmf_navigation import RMF_EXECUTOR_PREFIX, RmfNavigation, RmfTaskExecutor, load_waypoints, name_for_pose
from lekiwi_rmf.map_bundle import validate_map_bundle
from lekiwi_rmf.motion_constraints import (
    GRIPPER_GROUP, GRIPPER_JOINT, MAX_CONSTRAINTS, MAX_REGION_M, MAX_TIME_SEC as MOTION_MAX_TIME_SEC,
    OPERATIONS as MOTION_OPERATIONS, PLANNING_FRAME, SCHEMA as MOTION_SCHEMA, TOOL_LINK, group_states,
)
from lekiwi_rmf.object_cameras import config_directory
from lekiwi_rmf.spatial_anchors import SCHEMA as SPATIAL_SCHEMA
from lekiwi_rmf.arm_trajectory import ARM_JOINTS, JOINT_LIMITS
from lekiwi_rmf.skills import (
    BASE_COMMANDS, UNDECLARED_EFFECTS, catalog, load_registry, skill_parameters,
)


# The joint and base-command mapping a plan was made for; a different body is refused, never guessed.
BODY_PROFILE = 'lekiwi:' + hashlib.sha256(json.dumps([*ARM_JOINTS, *BASE_COMMANDS]).encode()).hexdigest()[:16]
REFERENCE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9._:@/-]{0,127}$')
TASK_ID = re.compile(r'^[A-Za-z0-9._-]{1,128}$')
ARM_SCOPED = {*FINAL_JOINT_GROUPS, 'skill', 'arm_jog'}
CHECKPOINT_FIELDS = {'summary', 'goal', 'interpretation', 'references', 'plan', 'remote_commands',
                     'generations', 'resources', 'progress', 'pending_verifications'}
COMPENSATION_INTENTS = {'restore': ('reversible',), 'repair': ('reversible', 'compensable'),
                        'isolate': ('reversible', 'compensable', 'irreversible'),
                        'record': ('reversible', 'compensable', 'irreversible')}
class TaskGateway(Node):
    def __init__(self, **kwargs):
        super().__init__('robot_tasks', **kwargs)
        domain = self.context.get_domain_id()
        suffix = f'_{domain}' if domain else ''
        if self.get_parameter('use_sim_time').value:
            suffix += '_sim'
        self.declare_parameter('database_path', str(Path.home() / f'.ros/lekiwi_tasks{suffix}.sqlite3'))
        self.declare_parameter('navigation_timeout_sec', 180.0)
        # The arm capabilities are off unless config/robot_tasks.yaml, their tracked switch, enables them.
        # The explorer's tracked allow_search owns availability of the search action server.
        self._enabled = {name: self.declare_parameter(*spec['switch']).value for name, spec in CAPABILITIES.items()}
        # Who owns base motion: the RMF traffic manager, or this gateway's Nav2
        # path. The manifest publishes it so a client sees it before submitting.
        self._base_authority = self.declare_parameter('base_authority', 'gateway').value
        if self._base_authority not in ('rmf', 'gateway'):
            raise ValueError("base_authority must be 'rmf' or 'gateway'")
        self._allow_unreserved_skill_base = self.declare_parameter('allow_unreserved_skill_base', False).value
        self._authority = AuthorityPolicy.load(
            self.declare_parameter('authority_policy_file',
                                   str(config_directory() / 'authority_policy.yaml')).value)
        self.declare_parameter('nav_graph_file', str(config_directory().parent / 'maps' / 'nav_graph.yaml'))
        self.declare_parameter('rmf_fleet_config', str(config_directory() / 'fleet_config.yaml'))
        self._capture = TaskCapture(self, self.declare_parameter(
            'capture_directory', str(Path.home() / '.ros/lekiwi/captures')).value)
        # Empty selects config/robot_skills.yaml, as in the skill runner; set both or neither.
        self.declare_parameter('registry_file', '')
        self.declare_parameter('map_bundle', '')
        # The Nav2 profile whose footprint admits a standoff pose; the launch passes the one Nav2 runs.
        self.declare_parameter('navigation_params_file', str(config_directory() / 'nav2_params.yaml'))
        # An object target is refused when its sigma_m exceeds this share of the standoff distance.
        self._sigma_ratio = self.declare_parameter('object_target_max_sigma_ratio', 0.5).value
        if type(self._sigma_ratio) not in (float, int) or not 0 < self._sigma_ratio <= 1:
            raise ValueError('object_target_max_sigma_ratio must be within (0, 1]')
        self._object_target_age = self.declare_parameter('object_target_max_age_sec', 5.0).value
        if (type(self._object_target_age) not in (float, int) or not math.isfinite(self._object_target_age)
                or self._object_target_age <= 0):
            raise ValueError('object_target_max_age_sec must be positive and finite')
        # The calibration MoveIt applies to the claw's limits and endpoints; empty in simulation.
        self.declare_parameter('arm_calibration_file', '')
        try:
            # Experimental skills run only through an acquisition protocol, never a user task.
            self._registry = load_registry(self.get_parameter('registry_file').value or None)
        except (OSError, ValueError) as error:
            self.get_logger().error(f'skill registry unavailable: {error}')
            self._enabled['skill'], self._registry = False, {}
        self._skills = catalog(self._registry)
        self._timeout = self.get_parameter('navigation_timeout_sec').value
        if type(self._timeout) not in (float, int) or not math.isfinite(self._timeout) or self._timeout <= 0:
            raise ValueError('navigation_timeout_sec must be positive and finite')
        self._journal = TaskJournal(self.get_parameter('database_path').value)
        self._waypoints = load_waypoints(self.get_parameter('nav_graph_file').value)
        self._rmf_tasks = RmfTaskExecutor(self._journal, self._update, self._rmf_stop_confirmed)
        self._rmf = None
        self._skill_effects = {skill['skill_id']: skill['effects'] for skill in self._skills}
        # Dispatched tasks observed live by this process; recovered ones stay uncertain until then.
        self._live = set()
        self._resource_snapshot = None
        self._authority_epoch = uuid.uuid4().hex
        self._pending = {}
        self._replies = SimpleQueue()
        self._queried = {}
        self._sent = set()
        self._started = {}
        # Monotonic admission and dispatch times of tasks this process saw; a restart loses only samples.
        self._budget, self._admitted_at, self._dispatched_at = LatencyBudget('task'), {}, {}
        self._recovering = {row['id'] for row in self._active() if row['dispatched']}
        self._observed = {capability: set() for capability in CAPABILITIES}
        self._terminal_seen = {}
        self._base_stop_since = {}
        self._navigation = NavigationPause()
        self._children = NavigationObserver(self, (*CHILD_ACTIONS, CONTROLLER_ACTION))
        self._pausing = {row['id'] for row in self._active()
                         if row['capability'] == 'navigate' and row['pause_requested']
                         and row['dispatched'] and not row['cancel_requested']}
        self._pause_started = {identifier: time.monotonic() - 3.0 for identifier in self._pausing}
        self._unknown_results = {}
        self._unknown_cancels = {}
        self._unknown_since = {}
        self._guard = (False, 0.0)
        self._ack = (b'', 0.0)
        self._action_clients = {}
        self._result_clients = {}
        self._cancel_clients = {}
        self._stop_clients = {}
        self._arm_stop_client = self.create_client(GetExecutionStop, ARM_SCOPE_STOP)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._events = self.create_publisher(String, '/robot/tasks/events', latched)
        self._map_publisher = self.create_publisher(String, '/robot/map_context', latched)
        bundle_path = self.get_parameter('map_bundle').value
        self._map_context = {'ready': False}
        if bundle_path:
            bundle = validate_map_bundle(bundle_path)
            self._map_context = {'ready': True, 'map_id': hashlib.sha256(Path(bundle_path).read_bytes()).hexdigest(),
                                 'epoch': uuid.uuid4().hex, 'started_at': self.get_clock().now().nanoseconds / 10**9,
                                 'places': bundle.places}
        self._map_publisher.publish(String(data=json.dumps(self._map_context)))
        # The measured arm pose backs a finished reach or gripper whose MoveIt result carries no
        # executed trajectory; the gateway keeps only the newest sample.
        self._measured = None
        self.create_subscription(JointState, '/joint_states', self._measured_joints, 10)
        for capability, bounds in (
            ('explore', {'max_duration_sec': math.inf, 'max_radius_m': math.inf}),
            ('search', {**dict.fromkeys(SEARCH_LIMITS, math.inf), 'target_coverage': 1}),
        ):
            setattr(self, CAPABILITIES[capability]['defaults_attr'], None)
            self.create_subscription(String, f'/robot/{capability}/defaults',
                                     lambda msg, name=capability, limits=bounds: self._executor_defaults(
                                         msg, name, limits), latched)
        self._owner = self.create_publisher(UUID, '/robot/explore/navigation_owner', 10)
        self.create_subscription(Bool, '/safety/base_motion_permitted',
                                 lambda msg: self._navigation.permission(msg.data, time.monotonic()), latched)
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state',
                                 lambda msg: self._navigation.collision(msg.action_type == CollisionMonitorState.STOP,
                                                                       msg.polygon_name, time.monotonic()), 1)
        self.create_subscription(Bool, '/robot/explore/navigation_guard_ready', self._guard_ready, 1)
        self._arm_ack = (b'', 0.0)
        self.create_subscription(UUID, ARM_START_ACK, self._ack_arm, 10)
        self.create_subscription(UUID, '/robot/explore/navigation_guarded', self._guard_ack, 10)
        clients = {}
        for capability, spec in CAPABILITIES.items():
            if 'action' not in spec:
                continue
            name, action = spec['action']
            if name not in clients:
                # Capabilities executed by one action server share its clients and observations.
                clients[name] = (ActionClient(self, action, name),
                                 self.create_client(action.Impl.GetResultService, f'{name}/_action/get_result'),
                                 self.create_client(CancelGoal, f'{name}/_action/cancel_goal'))
                users = [other for other, item in CAPABILITIES.items() if item.get('action', ('',))[0] == name]
                self.create_subscription(action.Impl.FeedbackMessage, f'{name}/_action/feedback', self._feedback, 10)
                self.create_subscription(GoalStatusArray, f'{name}/_action/status',
                                         lambda message, users=users: self._status(message, users), latched)
            (self._action_clients[capability], self._result_clients[capability],
             self._cancel_clients[capability]) = clients[name]
            if spec.get('stop_fields'):
                self._stop_clients[capability] = self.create_client(GetExecutionStop, stop_service(name))
        self.create_service(Trigger, '/robot/capabilities', self._capabilities)
        for name, handler in (('validate', self._api_validate), ('submit', self._api_submit),
                              ('status', self._api_status), ('events', self._api_events),
                              ('cancel', self._api_cancel), ('transfer', self._api_transfer),
                              ('compensate', self._api_compensate), ('verify_place', self._api_verify_place)):
            self.create_service(TaskApi, TASK_API[name], self._api(handler, submit=name == 'submit'))
        # Holders of exclusive resources, for nodes that enforce them outside this gateway.
        self._resources = self.create_publisher(String, '/robot/resources', latched)
        self._publish_resources()
        self.create_timer(0.2, self._publish_resources, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._observation_status = self.create_client(Trigger, '/robot/observations/status')
        # Only to report availability; clients call the detector's query service directly.
        self._perception_query = self.create_client(SetPerceptionQuery, '/robot/perception/set_query')
        self._perception_profile = self.create_client(ApplyPerceptionProfile, '/robot/perception/apply_profile')
        # Only to report availability; planners call the motion solver directly.
        self._motion = self.create_client(TaskApi, MOTION_SERVICE)
        self._gripper_states, self._gripper_limits = self._gripper_model()
        self._resolver_setup()
        if self._base_authority == 'rmf':
            self._rmf = RmfNavigation(
                self, self.get_parameter('rmf_fleet_config').value)
        self._distance = NavigationDistance()
        self._stationary_since = None
        self.create_subscription(Odometry, '/odom', self._observe_base_motion, 1)
        self.create_service(Trigger, '/robot/navigation/odometry', self._odometry)
        self._diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(1.0, self._health, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.2, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _health(self):
        message = DiagnosticArray(status=[self._budget.status()])
        message.header.stamp = self.get_clock().now().to_msg()
        self._diagnostics.publish(message)

    def _ack_arm(self, message):
        self._arm_ack = bytes(message.uuid), time.monotonic()

    def _observe_base_motion(self, message):
        prior, meters = self._distance.sample_at, self._distance.meters
        self._distance.update(message)
        sample = self._distance.sample_at
        twist = message.twist.twist
        speeds = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not self._distance.status()['ready'] or not all(math.isfinite(speed) for speed in speeds):
            self._stationary_since = None
        elif sample != prior:
            stationary = (math.hypot(*speeds[:2]) <= 0.01 and abs(speeds[2]) <= 0.03
                          and self._distance.meters - meters <= 0.01 * (sample - prior))
            if not stationary:
                self._stationary_since = None
            elif self._stationary_since is None or sample - prior > 0.5:
                self._stationary_since = sample

    def _rmf_stop_confirmed(self, terminal_at, now):
        since = self._stationary_since
        return (
            since is not None
            and now - max(since, terminal_at) >= 0.5
            and now - self._distance.sample_at <= 0.5
            and self._distance.status()['ready']
            and not self._observed['navigate']
            and self._server_id('navigate') != ''
            and not self._children.busy(include_replaced=True)
        )

    def _measured_joints(self, message):
        self._measured = (time.monotonic(), dict(zip(message.name, message.position)))

    def _check_capture(self, values):
        camera = values.get('camera', 'front')
        if self._capture.fresh(camera, values.get('max_age_sec', 2.0)) is None:
            raise Refused('precondition_failed', f'{camera} camera has no fresh frame',
                          retryable=True, next_condition='wait_camera', field='camera')

    def _place(self, name, map_id, epoch):
        if (map_id, epoch) != (self._map_context.get('map_id'), self._map_context.get('epoch')):
            raise Refused('map_unaligned', 'the approved map context changed', next_condition='refresh_reference')
        place = self._map_context.get('places', {}).get(name)
        if place is None:
            raise Refused('map_unaligned', 'the requested place is outside the approved map')
        return place

    def _api_verify_place(self, values):
        if set(values) != {'place', 'map_id', 'map_epoch'} or not all(
                isinstance(value, str) and value for value in values.values()):
            raise Refused('invalid_request', 'place, map_id and map_epoch are required')
        place = self._place(values['place'], values['map_id'], values['map_epoch'])
        sample = self._stationary_since
        now = time.monotonic()
        if (sample is None or now - sample < 0.5 or now - self._distance.sample_at > 0.5
                or not self._distance.status()['ready'] or self._observed['navigate']
                or self._children.busy(include_replaced=True)):
            return {'holds': None, 'reason': 'stationary_base_unconfirmed'}
        try:
            position = self.map_position('place')
        except Refused:
            return {'holds': None, 'reason': 'map_pose_unavailable'}
        return {'holds': math.dist(position, (place['x'], place['y'])) <= place['radius_m'],
                'reason': 'localized_stationary_base', 'position': list(position)}

    def _check_navigation(self, values):
        """RMF owns the base only on its waypoint graph; a free pose is refused, never routed."""
        if 'place' in values:
            if self._base_authority != 'gateway':
                raise Refused('capability_unavailable', 'named map places require gateway navigation')
            self._place(values['place'], values['map_id'], values['map_epoch'])
            self.map_position('place')
            return
        if self._base_authority == 'gateway':
            if 'waypoint' in values and values['waypoint'] not in self._waypoints:
                raise Refused('precondition_failed', f'unknown waypoint {values["waypoint"]}', field='waypoint')
            return
        if 'waypoint' in values:
            if values['waypoint'] not in self._waypoints:
                raise Refused('precondition_failed', f'unknown waypoint {values["waypoint"]}', field='waypoint')
        elif 'x' in values:
            if name_for_pose(self._waypoints, values['x'], values.get('y', 0.0)) is None:
                raise Refused('precondition_failed',
                              'RMF navigates by waypoint; this pose is not on the nav graph',
                              next_condition='choose_waypoint', field='target')
        else:
            raise Refused('precondition_failed', 'RMF navigates by waypoint; resolve the target first',
                          next_condition='choose_waypoint', field='target')
        # The route and its progress belong to RMF, so this gateway cannot honour a budget it cannot measure.
        for bounded in ('deadline_unix_sec', 'max_travel_m'):
            if bounded in values:
                raise Refused('precondition_failed', f'RMF owns the route; {bounded} cannot be enforced',
                              field=bounded)
        if self._rmf is None or not self._rmf.available():
            raise Refused('capability_unavailable', 'RMF fleet task interface unavailable',
                          retryable=True, next_condition='wait_fleet')

    def _execute_capture(self, row):
        identifier, values = row['id'], json.loads(row['parameters'])
        camera = values.get('camera', 'front')
        frame = self._capture.fresh(camera, values.get('max_age_sec', 2.0))
        if frame is None:
            self._update(identifier, 'failed', 'camera frame went stale before dispatch', code='incomplete')
            return
        try:
            result = self._capture.save(identifier, camera, values.get('label', ''), frame)
        except Exception as error:  # noqa: BLE001 - a failed artifact is a failed task
            self._update(identifier, 'failed', f'capture failed: {error}', code='executor_error')
            return
        self._update(identifier, 'succeeded', f"captured {Path(result['path']).name}", result=result)

    def _active(self):
        return self._journal.active()

    def _row(self, identifier):
        return self._journal.row(identifier)

    def _update(self, identifier, state, detail, result=None, code=None):
        if result is not None:
            metadata = json.loads(self._row(identifier)['result']).get('_task')
            if metadata is not None:
                result = {**result, '_task': metadata}
        if not self._journal.update(identifier, state, detail, result, code):
            return
        row = self._row(identifier)
        self._events.publish(String(data=json.dumps(dict(row), default=lambda value: bytes(value).hex())))
        if state in TERMINAL:
            dispatched = self._dispatched_at.pop(identifier, None)
            self._admitted_at.pop(identifier, None)
            if dispatched is not None:
                self._budget.record('execution', time.monotonic() - dispatched)
            self._release_requests(identifier, row)

    def _release_requests(self, identifier, row):
        clients = ([('send', None), ('result', self._result_clients[row['capability']]),
                    ('cancel', self._cancel_clients[row['capability']])]
                   if 'action' in CAPABILITIES[row['capability']] else [])
        if row['capability'] in self._stop_clients:
            clients.append(('stop', self._stop_clients[row['capability']]))
        if row['capability'] in ARM_SCOPED:
            clients.append(('arm_stop', self._arm_stop_client))
        for kind, client in clients:
            key = (kind, identifier)
            future = self._pending.pop(key, None)
            if future is not None:
                if client is not None:
                    client.remove_pending_request(future)
                future.cancel()
            self._queried.pop(key, None)
        self._recovering.discard(identifier)
        self._sent.discard(identifier)
        self._started.pop(identifier, None)
        self._terminal_seen.pop(identifier, None)
        self._base_stop_since.pop(identifier, None)
        self._pausing.discard(identifier)
        self._pause_started.pop(identifier, None)
        self._unknown_results.pop(identifier, None)
        self._unknown_cancels.pop(identifier, None)
        self._unknown_since.pop(identifier, None)

    def _effects(self, capability, values):
        return CAPABILITIES[capability]['effects'] or self._skill_effects.get(values.get('skill_id'), UNDECLARED_EFFECTS)

    def _schema(self, capability):
        """The capability's parameter descriptor under this deployment's tracked limits.

        Admission enforces it and the manifest publishes it, so the two cannot differ.
        """
        spec = CAPABILITIES[capability]
        bounds = spec['bounds'](self) if 'bounds' in spec else {}
        return {**spec['schema'], 'properties': {name: {**item, **bounds.get(name, {})}
                                                 for name, item in spec['schema']['properties'].items()}}

    def _admit(self, request, *, dry_run=False):
        """Validate a task before dispatch.

        Returns (row, summary): an existing row with no summary for an idempotent retry,
        no row for a dry run, or the newly admitted row.
        """
        task_id, capability, values = self._envelope(request)
        if not isinstance(task_id, str) or not TASK_ID.match(task_id):
            raise Refused('invalid_request', 'task_id requires 1..128 ASCII letters, numbers, dots, hyphens or underscores')
        spec = CAPABILITIES[capability]
        check_object(spec['schema'], values)
        parameters = json.dumps(values, sort_keys=True, allow_nan=False)
        if len(parameters.encode()) > TASK_PARAMETER_BYTES:
            raise Refused('invalid_request', f'parameters exceed {TASK_PARAMETER_BYTES} bytes')
        effects = self._effects(capability, values)
        compensates = request.get('compensates') or {}
        digest = hashlib.sha256(json.dumps(
            {'capability': capability, 'parameters': values, 'goal': request.get('goal'),
             'compensates': compensates.get('task_id', '')}, sort_keys=True).encode()).hexdigest()
        row = self._row(task_id)
        if row is not None:
            if row['digest'] != digest:
                raise Refused('identity_conflict',
                              'task_id already has a different or unproven admission. Fetch its status.', task_id=task_id)
            # A retry after a lost reply returns what was admitted; it never sends a second goal.
            return row, None
        # The tracked limits and deadlines of this moment, exactly as the manifest states them.
        check_object(self._schema(capability), values, now=time.time())
        if not self._enabled[capability]:
            raise Refused('capability_unavailable', 'capability disabled by this deployment profile')
        if not self._authority.allows(request['owner'], capability):
            raise Refused('authority_denied', f'{request["owner"]} may not submit {capability}',
                          next_condition='use_owner')
        if 'defaults_attr' in spec and getattr(self, spec['defaults_attr']) is None:
            raise Refused('capability_unavailable', f'{capability} executor limits are unavailable',
                          retryable=True, next_condition='wait_capability_ready')
        if 'check' in spec:
            spec['check'](self, values)
        resources = CAPABILITY_RESOURCES[capability]
        self._check_request(capability, request, resources, values)
        self._journal.require_free(resources)
        if any(self._observed.values()) or self._children.busy():
            raise Refused('resource_busy', 'another ROS client has an active navigation, exploration, search, skill or arm goal',
                          holders=[{'resource': 'base', 'task_id': '', 'owner': 'external ROS client'}])
        native = bool(spec.get('native'))
        delegated = capability == 'navigate' and self._base_authority == 'rmf'
        if not (native or delegated) and not self._action_clients[capability].server_is_ready():
            raise Refused('capability_unavailable', 'capability action server unavailable',
                          retryable=True, next_condition='wait_capability_ready')
        effective = spec['effective'](self, values) if 'effective' in spec else None
        metadata = {'parameters': values, 'effective_parameters': effective}
        if capability == 'navigate':
            metadata['navigation_backend'] = 'rmf' if delegated else 'nav2'
        if capability == 'navigate' and 'max_travel_m' in values:
            meter = self._distance.status()
            if not meter['ready']:
                raise Refused('precondition_failed', 'bounded navigation requires fresh odometry',
                              retryable=True, next_condition='wait_odometry')
            metadata['odometry_origin'] = {'epoch': meter['epoch'], 'meters': meter['meters']}
        metadata['request'] = {key: request[key] for key in
                               ('goal', 'body_profile', 'frame', 'units', 'authority') if key in request}
        summary = {'capability': capability, 'parameters': values, 'effective_parameters': effective,
                   'resources': list(resources), 'effects': effects, 'body_profile': BODY_PROFILE, 'digest': digest}
        if dry_run:
            return None, summary
        goal_id = bytes(owned_goal_id().uuid) if capability == 'navigate' else uuid.uuid4().bytes
        row = self._journal.admit(task_id, capability, parameters, goal_id, result={'_task': metadata},
                                  resources=resources, owner=request['owner'], digest=digest,
                                  compensates=compensates.get('task_id', ''))
        self._admitted_at[task_id] = time.monotonic()
        self._publish_resources()
        return row, summary

    def _check_skill(self, values):
        """Refuse what the runner would reject, before any resource is held."""
        skill = self._registry.get(values['skill_id'])
        if skill is None or skill.status != 'qualified':
            raise Refused('competence_insufficient', f'{values["skill_id"]} is not a registered skill of this robot'
                          if skill is None else f'{skill.skill_id} is {skill.status}, not qualified',
                          skill_id=values['skill_id'], status=skill.status if skill else None)
        for pin in ('version', 'artifact_sha256'):
            if values[pin] != getattr(skill, pin):
                raise Refused('competence_insufficient', f'{skill.skill_id} is registered with {pin} '
                              f'{getattr(skill, pin)}, not {values[pin]}', skill_id=skill.skill_id,
                              version=skill.version, artifact_sha256=skill.artifact_sha256)
        try:
            skill_parameters(skill, json.dumps(values.get('parameters', {}), allow_nan=False))
        except ValueError as error:
            raise Refused('invalid_request', str(error)) from error

    def _check_request(self, capability, request, resources, values):
        """Refuse a plan made for another body, frame, unit system or resource set."""
        body = request.get('body_profile')
        if body is not None and body != BODY_PROFILE:
            raise Refused('body_profile_mismatch', f'request is for body {body}; this robot is {BODY_PROFILE}')
        frame, native = request.get('frame'), CAPABILITIES[capability].get('frame')
        if frame is not None and frame != native:
            raise Refused('map_unaligned', f'{capability} takes {native or "no"} frame coordinates, not {frame!r}',
                          next_condition='fix_request', field='frame')
        if request.get('units', 'si') != 'si':
            raise Refused('unit_mismatch', 'parameters are SI: metres, radians, seconds', field='units')
        declared = request.get('resources')
        if declared is not None and (len(set(declared)) != len(declared) or set(declared) != set(resources)):
            raise Refused('resource_mismatch', f'{capability} uses exactly {sorted(resources)}', field='resources')
        compensates = request.get('compensates')
        if compensates is not None:
            self._journal.fence(compensates['task_id'], compensates['generation'], request['owner'], reconciled=True)
            self._journal.compensation_step(compensates['task_id'], capability, values)

    def _api(self, handler, *, submit=False):
        """Decode and validate one task API request."""
        def call(request, response):
            response.schema = TASK_API_SCHEMA
            task_id = None
            try:
                if request.schema != TASK_API_SCHEMA:
                    raise Refused('schema_incompatible', f'this service requires schema {TASK_API_SCHEMA}',
                                  supported=[TASK_API_SCHEMA])
                if len(request.request_json.encode()) > 32768:
                    raise Refused('invalid_request', 'request exceeds 32768 bytes')
                values = json.loads(request.request_json or '{}')
                if not isinstance(values, dict):
                    raise Refused('invalid_request', 'request must be a JSON object')
                if submit:
                    task_id = values.get('task_id')
                result = handler(values)
                response.ok, response.response_json = True, json.dumps(result, allow_nan=False, sort_keys=True)
            except Refused as error:
                response.ok, response.error, response.detail = False, error.code, str(error)
                data = error.data
                if isinstance(task_id, str) and TASK_ID.fullmatch(task_id) and self._row(task_id) is None:
                    data = {**data, 'accepted': False}
                response.response_json = json.dumps(data, allow_nan=False, sort_keys=True)
            except (ValueError, TypeError, KeyError, OverflowError, RecursionError) as error:
                response.ok, response.error, response.detail = False, 'invalid_request', str(error)
                response.response_json = json.dumps(Refused('invalid_request', '').data, sort_keys=True)
            return response
        return call

    @staticmethod
    def _envelope(values):
        allowed = {'task_id', 'capability', 'parameters', 'owner', 'goal', 'body_profile', 'frame', 'units',
                   'resources', 'authority', 'compensates'}
        if set(values) - allowed:
            raise Refused('invalid_request', f'unknown request fields {sorted(set(values) - allowed)}')
        if values.get('capability') not in CAPABILITIES:
            raise Refused('invalid_request', 'unsupported capability', field='capability')
        parameters = values.get('parameters', {})
        if not isinstance(parameters, dict):
            raise Refused('invalid_request', 'parameters must be an object')
        owner = values.get('owner')
        if not isinstance(owner, str) or not REFERENCE.match(owner):
            raise Refused('invalid_request', 'owner requires a 1..128 character agent or worker reference')
        authority = values.get('authority')
        if authority is not None and (not isinstance(authority, str) or not REFERENCE.match(authority)):
            raise Refused('invalid_request', 'authority is a policy or approval reference, never a credential')
        goal = values.get('goal')
        if goal is not None and (not isinstance(goal, dict) or set(goal) - {'id', 'revision'}
                                 or not isinstance(goal.get('id'), str) or not REFERENCE.match(goal['id'])
                                 or type(goal.get('revision', 0)) is not int or goal.get('revision', 0) < 0):
            raise Refused('invalid_request', 'goal requires an id and an optional nonnegative integer revision')
        compensates = values.get('compensates')
        if compensates is not None and (not isinstance(compensates, dict) or set(compensates) != {'task_id', 'generation'}
                                        or not isinstance(compensates['task_id'], str)
                                        or type(compensates['generation']) is not int):
            raise Refused('invalid_request', 'compensates requires the original task_id and generation')
        if any(key in values and not isinstance(values[key], str) for key in ('body_profile', 'frame', 'units')):
            raise Refused('invalid_request', 'body_profile, frame and units are strings')
        resources = values.get('resources')
        if resources is not None and (not isinstance(resources, list) or not all(isinstance(r, str) for r in resources)):
            raise Refused('invalid_request', 'resources is a list of resource names')
        return values.get('task_id'), values['capability'], parameters

    def _api_validate(self, values):
        row, summary = self._admit(values, dry_run=True)
        return {'valid': True, 'existing': self._view(row) if row is not None else None, 'request': summary}

    def _api_submit(self, values):
        row, summary = self._admit(values)
        return {'admitted': summary is not None, 'existing': summary is None, 'task': self._view(row)}

    def _task_row(self, values):
        identifier = values.get('task_id')
        if not isinstance(identifier, str):
            raise Refused('invalid_request', 'task_id must be a string')
        generation = values.get('generation')
        if generation is not None and type(generation) is not int:
            raise Refused('invalid_request', 'generation must be an integer')
        row = self._row(identifier)
        if row is None:
            raise Refused('not_found', 'task not found')
        return row, generation

    def _api_status(self, values):
        row, generation = self._task_row(values)
        if generation is not None:
            # Reading the journal with its own generation is how a successor reconciles.
            self._journal.reconcile(row['id'], generation)
        return {'task': self._view(self._row(row['id']))}

    def _api_events(self, values):
        cursor, limit, identifier = values.get('cursor', 0), values.get('limit', 100), values.get('task_id', '')
        if type(cursor) is not int or cursor < 0 or type(limit) is not int or not 1 <= limit <= 100:
            raise Refused('invalid_request', 'cursor is a nonnegative integer and limit is 1..100')
        if not isinstance(identifier, str):
            raise Refused('invalid_request', 'task_id must be a string')
        if identifier and values.get('generation') is not None:
            row, generation = self._task_row(values)
            self._journal.reconcile(row['id'], generation)
        return self._journal.events_since(cursor, identifier, limit)

    def _api_cancel(self, values):
        identifier = values.get('task_id', '')
        if not isinstance(identifier, str):
            raise Refused('invalid_request', 'task_id must be a string')
        requester = values.get('requester', '')
        if requester and (not isinstance(requester, str) or not REFERENCE.match(requester)):
            raise Refused('invalid_request', 'requester is a 1..128 character reference')
        if not identifier:
            active = self._active()
            identifier = active[0]['id'] if active else ''
        row, generation = self._task_row({**values, 'task_id': identifier})
        if generation is not None:
            # A fenced caller cannot stop work it no longer owns; an unfenced stop is always accepted.
            self._journal.fence(row['id'], generation)
        accepted = row['state'] not in TERMINAL
        if accepted:
            self._journal.request_cancel(row['id'], requester=requester or 'task_api')
            if row['state'] != 'unknown':
                self._update(row['id'], 'canceling', 'cancellation requested; awaiting terminal ROS result')
        view = self._view(self._row(row['id']))
        return {'accepted': accepted, 'receipt': view['cancel'], 'stop': view['stop'], 'task': view}

    def _api_transfer(self, values):
        if set(values) - {'task_id', 'generation', 'owner', 'new_owner', 'checkpoint'}:
            raise Refused('invalid_request', 'transfer takes task_id, generation, owner, new_owner and checkpoint')
        row, generation = self._task_row(values)
        owner, successor, checkpoint = values.get('owner'), values.get('new_owner'), values.get('checkpoint')
        if generation is None or not all(isinstance(value, str) and REFERENCE.match(value) for value in (owner, successor)):
            raise Refused('invalid_request', 'transfer requires generation, owner and new_owner references')
        if (not isinstance(checkpoint, dict) or set(checkpoint) - CHECKPOINT_FIELDS
                or not isinstance(checkpoint.get('summary'), str) or not 1 <= len(checkpoint['summary']) <= 2000
                or len(json.dumps(checkpoint, allow_nan=False)) > 16384):
            raise Refused('invalid_request', f'checkpoint is at most 16 KiB of {sorted(CHECKPOINT_FIELDS)} '
                          'with a readable summary; never credentials')
        row = self._journal.transfer(row['id'], generation, owner, successor, checkpoint)
        self._publish_resources()
        return {'task': self._view(row), 'generation': row['generation'], 'previous_generation': generation}

    def _api_compensate(self, values):
        if set(values) - {'task_id', 'generation', 'owner', 'plan'}:
            raise Refused('invalid_request', 'compensate takes task_id, generation, owner and plan')
        row, generation = self._task_row(values)
        plan = values.get('plan')
        if generation is None or not isinstance(values.get('owner'), str):
            raise Refused('invalid_request', 'compensate requires generation and owner')
        if (not isinstance(plan, dict) or set(plan) - {'intent', 'steps', 'note'} or plan.get('intent') not in COMPENSATION_INTENTS
                or not isinstance(plan.get('steps', []), list) or len(plan.get('steps', [])) > 8
                or not isinstance(plan.get('note', ''), str) or len(plan.get('note', '')) > 2000):
            raise Refused('invalid_request', f'plan has intent {sorted(COMPENSATION_INTENTS)}, at most 8 steps and a note')
        steps = plan.get('steps', [])
        for step in steps:
            if (not isinstance(step, dict) or set(step) != {'capability', 'parameters'}
                    or step['capability'] not in CAPABILITIES):
                raise Refused('invalid_request', 'each step is {capability, parameters}')
            try:
                task_values(step['capability'], json.dumps(step['parameters'], allow_nan=False))
            except (ValueError, TypeError) as error:
                raise Refused('invalid_request', f'step {step["capability"]}: {error}') from error
        if row['state'] not in TERMINAL:
            raise Refused('precondition_failed', 'cancel the task and wait for its confirmed stop before compensating',
                          retryable=True, next_condition='wait_task_terminal')
        reversibility = self._effects(row['capability'], json.loads(row['parameters']))['reversibility']
        if reversibility not in COMPENSATION_INTENTS[plan['intent']]:
            raise Refused('irreversible_effect', f'a {reversibility} effect cannot be {plan["intent"]}d; '
                          'stop, isolate and record it instead')
        compensation = {'plan': {'intent': plan['intent'], 'steps': steps, 'note': plan.get('note', '')},
                        'status': 'planned' if steps else 'recorded', 'recorded_at': time.time(),
                        'reversibility': reversibility, 'automatic': False,
                        # Compensation repairs state; it never achieves or replaces the original goal.
                        'counts_as_goal_success': False,
                        'material_rollback': reversibility == 'reversible' and plan['intent'] == 'restore',
                        'original_state': row['state'], 'tasks': {}}
        row = self._journal.record_compensation(row['id'], generation, values['owner'], compensation)
        return {'task': self._view(row)}

    def _view(self, row):
        """Separate dimensions of one task: command phase, stop, effect evidence and goal verification."""
        result = json.loads(row['result'])
        metadata = result.get('_task', {})
        state, identifier = row['state'], row['id']
        terminal = state in TERMINAL
        if state == 'unknown':
            phase = 'uncertain'
        elif not terminal and not row['dispatched']:
            phase = 'admitted'
        elif not terminal and row['navigation_stopped']:
            # Its native attempt already ended; the journal holds the pause, not a live executor.
            phase = 'paused'
        elif not terminal and identifier in self._recovering and identifier not in self._live:
            phase = 'uncertain'
        elif state == 'paused':
            phase = 'paused'
        elif not terminal:
            phase = 'running'
        elif not row['dispatched']:
            phase = 'not_started'
        else:
            phase = 'stopped' if state == 'canceled' else 'execution_finished'
        outcome = None
        if terminal:
            outcome = 'unknown' if result.get('outcome_known') is False else state
        if terminal:
            stop = 'confirmed'
        elif phase == 'uncertain':
            stop = 'uncertain'
        elif row['cancel_requested']:
            stop = 'stopping'
        else:
            stop = 'not_requested'
        observed = CAPABILITIES[row['capability']].get('effect', lambda _state, _result: None)(state, result)
        effect = {'observed': observed is not None, 'verified_by_robot': False, **(observed or {})}
        effects = self._effects(row['capability'], json.loads(row['parameters']))
        compensation = json.loads(row['compensation'] or 'null')
        request = metadata.get('request', {})
        exploration = {}
        if row['capability'] == 'explore' and row['dispatched']:
            exploration['exploration_checkpoint_id'] = (
                json.loads(row['parameters']).get('resume_task_id') or bytes(row['goal_id']).hex())
        return {
            'task_id': identifier, 'capability': row['capability'], 'state': state, 'detail': row['detail'],
            # The stable reason of a pause, an unconfirmed state or a terminal result; `detail` is for people.
            'reason_code': result.get('reason_code'),
            'api_schema': row['api_schema'], 'owner': row['owner'], 'generation': row['generation'],
            'reconciled': row['reconciled_generation'] == row['generation'],
            'resources': json.loads(row['resources']), 'holding_resources': not terminal,
            'execution': {'phase': phase, 'dispatched': bool(row['dispatched']), 'outcome': outcome},
            'cancel': json.loads(row['cancel_receipt'] or 'null'),
            'cancel_reason': CANCEL_REASONS.get(row['cancel_requested']), 'stop': stop, 'effect': effect,
            # Only the authorized verifier can credit the goal; the robot never does.
            'goal': {**(request.get('goal') or {}), 'verified': None, 'verifier': 'recuriant'},
            'effects': effects, 'compensation': compensation,
            'compensation_required': (terminal and bool(row['dispatched']) and state != 'succeeded'
                                      and not result.get('goal_rejected')
                                      and effects['reversibility'] != 'reversible' and compensation is None),
            'compensates': row['compensates'] or None,
            'checkpoint': json.loads(row['checkpoint'] or 'null'),
            'parameters': metadata.get('parameters'), 'effective_parameters': metadata.get('effective_parameters'),
            'times': self._journal.times(identifier), 'cursor': self._journal.last_event(identifier),
            'journal_id': self._journal.journal_id,
            **exploration,
            'result': {key: value for key, value in result.items() if key != '_task'}}

    def _publish_resources(self):
        state = self._journal.resource_state()
        holder = state['perception_query']
        row = self._row(holder['task_id']) if holder is not None else None
        if row is not None and row['capability'] == 'search':
            # The label the detector asks for while this search holds the query; it restores its own on release.
            holder['query'] = [json.loads(row['parameters'])['query']]
        arm = state['arm']
        arm_task = self._row(arm['task_id']) if arm is not None else None
        if arm_task is not None and arm_task['capability'] in ARM_SCOPED:
            result = json.loads(arm_task['result'])
            task = result['_task']
            values = task['effective_parameters'] or task['parameters']
            capability = arm_task['capability']
            if capability == 'reach':
                joints = values['joints']
            elif capability == 'gripper':
                joints = {GRIPPER_JOINT: values['position_rad']}
            elif capability == 'arm_jog':
                joints = {values['joint']: values['position_rad']}
            else:
                joints = {}
            arm['execution'] = {'goal_id': bytes(arm_task['goal_id']).hex(), 'joints': joints, 'capability': capability,
                                'deadline_unix_sec': task['parameters'].get('deadline_unix_sec'),
                                'seal': result.get('arm_parent_terminal') is True}
        base = state['base']
        if self._base_authority == 'rmf':
            base_owner = 'rmf'
        else:
            base_owner = base['owner'] if base is not None and base.get('owner') else 'gateway'
        snapshot = {'schema': 1, 'journal_id': self._journal.journal_id, 'resources': state,
                    'base_authority': self._base_authority, 'base_owner': base_owner,
                    'authority_epoch': self._authority_epoch,
                    'base_command_source': self._base_command_source(base)}
        self._resource_snapshot = snapshot
        self._resources.publish(String(data=json.dumps(snapshot, sort_keys=True)))

    def _base_command_source(self, holder):
        if holder is not None:
            task = self._row(holder['task_id'])
            if task is None or not task['dispatched'] or task['state'] not in ('starting', 'running'):
                return 'none'
            result = json.loads(task['result'])
            if result.get('arm_parent_terminal') is True or result.get('base_parent_terminal') is True:
                return 'none'
            if task['capability'] in ('navigate', 'explore', 'search'):
                return 'navigation'
            return 'skill' if task['capability'] == 'skill' else 'none'
        navigating = self._base_authority == 'rmf' or any(self._observed[name] for name in ('navigate', 'explore', 'search'))
        skilling = bool(self._observed['skill'])
        if self._observed['reach'] or self._observed['gripper'] or self._children.unfinished(CONTROLLER_ACTION):
            return 'none'
        if skilling:
            return 'skill' if self._allow_unreserved_skill_base and not navigating else 'none'
        return 'navigation' if navigating or self._children.busy() else 'manual'

    def _executor_defaults(self, message, capability, limits):
        defaults = CAPABILITIES[capability]['defaults_attr']
        try:
            if len(message.data.encode()) > 4096:
                raise ValueError('executor defaults exceed 4096 bytes')
            values = json.loads(message.data)
            if (not isinstance(values, dict) or set(values) != limits.keys()
                    or any(type(value) not in (int, float) or not math.isfinite(value)
                           or not 0 < value <= limits[name] for name, value in values.items())):
                raise ValueError('invalid executor limits')
        except (ValueError, TypeError, RecursionError, OverflowError):
            setattr(self, defaults, None)
            self.get_logger().error(f'invalid {capability} defaults contract')
            return
        setattr(self, defaults, values)

    def _capability(self, name):
        """One manifest entry, derived from the descriptor that validates and executes the capability."""
        spec, schema = CAPABILITIES[name], self._schema(name)
        properties, effects = schema['properties'], spec['effects']
        preconditions = [
            {'condition': 'capability_enabled', 'switch': spec['switch'][0], 'satisfied': bool(self._enabled[name])}]
        if name == 'navigate' and self._base_authority == 'rmf':
            preconditions.append({'condition': 'rmf_available', 'satisfied': self._rmf is not None and self._rmf.available()})
        elif not spec.get('native'):
            preconditions.append({'condition': 'action_server_ready', 'action': spec['action'][0],
                                  'satisfied': self._action_clients[name].server_is_ready()})
        if 'defaults_attr' in spec:
            preconditions.append({'condition': 'executor_limits',
                                  'satisfied': getattr(self, spec['defaults_attr']) is not None})
        if name == 'skill':
            # A ready runner with no qualified entry cannot run anything, so it is not available.
            preconditions.append({'condition': 'skill_registry', 'satisfied': any(
                skill.status == 'qualified' for skill in self._registry.values())})
        return {
            'name': name, 'available': all(item['satisfied'] for item in preconditions),
            'parameters': list(properties),
            'required_parameters': [key for key, item in properties.items() if item.get('required')],
            'defaults': {key: item['default'] for key, item in properties.items() if 'default' in item},
            'description': spec['description'], 'resources': list(CAPABILITY_RESOURCES[name]),
            'units': {key: item['unit'] for key, item in properties.items() if 'unit' in item},
            'frame': spec.get('frame'), 'effects': effects,
            # What validation enforces, what the capability holds and needs, and how it can end.
            'schema': {**schema, 'resources': list(CAPABILITY_RESOURCES[name]), 'preconditions': preconditions,
                       'reason_codes': [*TERMINAL_CODES, *spec.get('reasons', ())]},
            **spec['advertise'](self)}

    @staticmethod
    def _body_profile():
        return {'id': BODY_PROFILE, 'arm_joints': list(ARM_JOINTS), 'base_commands': list(BASE_COMMANDS)}

    def _capabilities(self, _request, response):
        response.success = True
        response.message = json.dumps({'schema': 1,
            # Who owns the base right now; a client reads this before submitting.
            'base_authority': self._base_authority,
            'base_owner': self._resource_snapshot.get('base_owner') if self._resource_snapshot else None,
            'authority_policy': self._authority.classes(),
            'capabilities': [self._capability(name) for name in CAPABILITIES],
            'terminal_states': sorted(TERMINAL),
            # `reason_code` values of a task by kind of state, and what each refusal code means for a retry.
            'reason_codes': {'terminal': sorted({*TERMINAL_CODES, *(code for spec in CAPABILITIES.values()
                                                                    for code in spec.get('reasons', ()))}),
                             'paused': list(PAUSE_CODES), 'unknown': list(UNKNOWN_CODES)},
            'refusals': {code: {'retryable': retryable, 'next_condition': condition}
                         for code, (retryable, condition) in REFUSALS.items()},
            'map_context': self._map_context,
            'task_api': {'schemas': [TASK_API_SCHEMA], 'type': 'lekiwi_rmf/srv/TaskApi', 'services': TASK_API,
                         'body_profile': self._body_profile(), 'journal_id': self._journal.journal_id,
                         'resources': self._journal.resource_state(), 'resource_topic': '/robot/resources',
                         'description': ('Schema 2 separates admission, execution, stop and effect evidence; '
                                         'grants a generation (fencing token) per owner; serializes tasks whose '
                                         'resources overlap; returns cancel receipts; and replays journal events '
                                         'from a cursor.')},
            # Each observation record states its own `grounding` and `position`; the gateway sees neither.
            'observations': {'available': self._observation_status.service_is_ready(),
                             'schema': 1, 'grounding': 'per_observation',
                             'services': {'query': '/robot/observations/query',
                                          'evidence': '/robot/observations/evidence',
                                          'prepare': '/robot/observations/prepare',
                                          'pin': '/robot/observations/pin',
                                          'status': '/robot/observations/status'},
                             'events': '/robot/observations/events',
                             # Open-vocabulary detectors localize the active query; closed ones reject it.
                             # Every open observation records the query revision it ran under.
                             'query': {'available': self._perception_query.service_is_ready(),
                                       'service': '/robot/perception/set_query',
                                       'type': 'lekiwi_rmf/srv/SetPerceptionQuery',
                                       'profile': '/robot/perception/profile', **query_limits(),
                                       'description': 'The detector owns the query. Commissioning Set changes the '
                                                      'baseline and can check expected_revision. Managed goals acquire '
                                                      'and release a bounded lease by ID. The detector preserves the '
                                                      'baseline, including part relationships and learned concepts.'},
                             # Thresholds, suppression, resolution and budget form a proposal profile per
                             # recognizer; every observation records the revision it ran under.
                             'proposal_profile': {
                                 'available': self._perception_profile.service_is_ready(),
                                 'service': '/robot/perception/apply_profile',
                                 'type': 'lekiwi_rmf/srv/ApplyPerceptionProfile',
                                 'profile': '/robot/perception/profile',
                                 'description': 'Switch a recognizer to a tracked profile, an exact earlier revision, '
                                                'or a candidate selected by a recorded calibration study. '
                                                'expected_revision is required; the response reads back the '
                                                'profile in force.'}},
            # Only availability is observed here; clients query the object map and spatial memory directly.
            'objects': {'available': self._objects.service_is_ready(), 'schema': OBJECT_MAP_SCHEMA,
                        'service': OBJECTS_SERVICE, 'type': 'lekiwi_rmf/srv/QuerySpatial',
                        'estimates': 'local_landmark', 'verification': 'last_observed', 'qualified': 'per_object',
                        'navigate_target': 'object',
                        'description': ('Where labelled things were last estimated, in the current map revision. '
                                        'Entries are local landmark estimates, not identities: last_observed, never '
                                        'currently_verified, and qualified is false unless the position was measured '
                                        'under a validated calibration. Each entry states its method, sigma_m and '
                                        'state; look again before acting on one.')},
            'spatial': {'available': self._spatial.service_is_ready(), 'schema': SPATIAL_SCHEMA,
                        'service': SPATIAL_SERVICE, 'type': 'lekiwi_rmf/srv/QuerySpatial',
                        'pose': {'request': {'op': 'pose'}},
                        'description': 'Map revisions, anchors and projections; pose answers where the robot is '
                                       'in the current revision, for remembering a spot as an anchored target.'},
            'motion': {'available': self._motion.service_is_ready(), 'schema': MOTION_SCHEMA,
                       'service': MOTION_SERVICE, 'type': 'lekiwi_rmf/srv/TaskApi',
                       'operations': list(MOTION_OPERATIONS), 'planning_frame': PLANNING_FRAME, 'tool_link': TOOL_LINK,
                       'execute': 'reach', 'limits': {'max_constraints': MAX_CONSTRAINTS, 'max_region_m': MAX_REGION_M,
                                                      'max_time_sec': MOTION_MAX_TIME_SEC},
                       'description': ('Geometric feasibility over MoveIt: solve finds arm joints whose tool pose '
                                       'satisfies position (sphere/box around a point or an observed detection) and '
                                       'orientation (one tool axis within a cone) constraints, verified by MoveIt FK, '
                                       'collision check and optionally a motion plan; verify checks the current pose '
                                       'from fresh joint states. Answers are feasible, infeasible or unknown and hold '
                                       'only for the scene they were computed in.')},
            'examples': [{'capability': 'explore', 'parameters': {}},
                         {'capability': 'explore', 'parameters': {'revisit_known': True}}],
            'events': '/robot/tasks/events'})
        return response

    def _guard_ready(self, message):
        self._guard = message.data, time.monotonic()

    def _odometry(self, _request, response):
        result = self._distance.status()
        response.success = result['ready']
        response.message = json.dumps(result, allow_nan=False)
        return response

    def _guard_ack(self, message):
        self._ack = bytes(message.uuid), time.monotonic()

    @staticmethod
    def _navigation_backend(row):
        backend = json.loads(row['result']).get('_task', {}).get('navigation_backend')
        if backend == 'nav2' and row['server_id'].startswith(RMF_EXECUTOR_PREFIX):
            return None
        return backend

    def _feedback(self, message):
        row = self._journal.goal(bytes(message.goal_id.uuid))
        if row is None or row['state'] in TERMINAL:
            return
        if row['capability'] == 'navigate' and self._navigation_backend(row) != 'nav2':
            return
        self._live.add(row['id'])
        if row['cancel_requested'] or row['navigation_stopped']:
            return
        if (row['id'] in self._pausing or row['id'] in self._terminal_seen
                or json.loads(row['result']).get('reason_code') in STOP_UNCONFIRMED_CODES):
            return
        # The feedback field that names what a running goal is doing; Nav2 reports poses, not a stage.
        field = CAPABILITIES[row['capability']].get('feedback')
        stage = getattr(message.feedback, field) if field else 'navigating'
        paused = stage.startswith('paused:')
        self._update(row['id'], 'paused' if paused else 'running', stage, code='executor_paused' if paused else None)

    def _status(self, message, capabilities):
        for capability in capabilities:
            self._observed[capability] = {
                bytes(status.goal_info.goal_id.uuid) for status in message.status_list
                if status.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)}
        for status in message.status_list:
            row = self._journal.goal(bytes(status.goal_info.goal_id.uuid))
            if (row is not None and row['capability'] in capabilities and row['state'] not in TERMINAL
                    and not row['navigation_stopped']):
                if row['capability'] == 'navigate' and self._navigation_backend(row) != 'nav2':
                    continue
                if status.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING):
                    self._live.add(row['id'])
                if status.status in (4, 5, 6):
                    self._terminal_seen.setdefault(row['id'], time.monotonic())
                    if (row['server_id'] and self._server_id(row['capability']) == row['server_id']
                            and (row['capability'] in ARM_SCOPED or row['capability'] in ('explore', 'search'))):
                        result = json.loads(row['result'])
                        field = 'arm_parent_terminal' if row['capability'] in ARM_SCOPED else 'base_parent_terminal'
                        if result.get(field) is not True:
                            self._update(row['id'], row['state'], row['detail'],
                                         {**result, field: True}, result.get('reason_code'))
                            self._publish_resources()
                self._lookup_result(row)

    def _lookup_result(self, row):
        key = ('result', row['id'])
        client = self._result_clients[row['capability']]
        if (key in self._pending or not client.service_is_ready()
                or time.monotonic() - self._queried.get(key, 0.0) < 1.0):
            return
        action = CAPABILITIES[row['capability']]['action'][1]
        request = action.Impl.GetResultService.Request(goal_id=UUID(uuid=list(row['goal_id'])))
        server_id = self._server_id(row['capability'])
        future = client.call_async(request)
        self._queried[key] = time.monotonic()
        self._pending[key] = future
        future.add_done_callback(lambda done: self._queue_reply('result', row, done, server_id))

    def _result(self, identifier, future, server_id=''):
        if future.cancelled():
            return
        key = ('result', identifier)
        if self._pending.get(key) is future:
            self._pending.pop(key)
        row = self._row(identifier)
        if row['state'] in TERMINAL or row['navigation_stopped']:
            return
        capability = row['capability']
        spec = CAPABILITIES[capability]
        stop_uncertain = json.loads(row['result']).get('reason_code') in STOP_UNCONFIRMED_CODES
        try:
            response = future.result()
            result = spec.get('result', dict)(dict(message_to_ordereddict(response.result)))
            json.dumps(result, allow_nan=False)
        except Exception as error:
            self.get_logger().error(f'task result unconfirmed: {error}')
            if not stop_uncertain:
                self._update(identifier, 'unknown', 'result transport failed; termination unconfirmed',
                             code='result_unconfirmed')
            return
        if response.status == GoalStatus.STATUS_UNKNOWN:
            self._recovering.add(identifier)
            if server_id and self._server_id(capability) == server_id:
                if self._unknown_results.get(identifier) != server_id:
                    self._unknown_since[identifier] = time.monotonic()
                self._unknown_results[identifier] = server_id
            if not stop_uncertain:
                self._update(identifier, 'unknown', 'ROS server has no result; delivery or termination remains unconfirmed',
                             code='result_unconfirmed')
            return
        states = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_CANCELED: 'canceled', GoalStatus.STATUS_ABORTED: 'failed'}
        if response.status not in states:
            if not stop_uncertain:
                self._update(identifier, 'unknown', 'nonterminal ROS result', code='result_unconfirmed')
            return
        state = states[response.status]
        if capability in ARM_SCOPED:
            if not server_id or server_id != row['server_id']:
                return
            code = 'arm_stop_unconfirmed'
            if capability == 'skill' and result.get('arm_stopped') is True and result.get('base_stopped') is not True:
                code = 'base_stop_unconfirmed'
            self._update(identifier, 'unknown', 'arm executor ended; awaiting controller scope stop',
                         {**result, 'arm_parent_terminal': True, 'native_state': state}, code)
            self._publish_resources()
            return
        missing = [field.removesuffix('_stopped') for field in spec.get('stop_fields', ())
                   if result.get(field) is not True]
        if missing:
            detail = f'{capability} returned {state}; stop unconfirmed for {", ".join(missing)}'
            if row['detail'] != detail:
                proof = {'base_parent_terminal': True} if capability in ('explore', 'search') else {}
                self._update(identifier, 'unknown', detail, {**result, **proof, 'native_state': state},
                             f'{missing[0]}_stop_unconfirmed')
            return
        if state == 'succeeded' and (result.get('complete') is False or result.get('error_code', 0)):
            state = 'failed'
        detail = result.get('message') or result.get('error_msg') or result.get('detail') or state
        code = reason_code(capability, state, result)
        if row['cancel_requested'] == 2:
            state, detail, code = 'failed', f'navigation deadline reached; ROS terminal state: {state}', 'budget_exhausted'
        if row['capability'] == 'navigate' and identifier in self._pausing and not row['cancel_requested']:
            if response.status == GoalStatus.STATUS_SUCCEEDED and not result.get('error_code', 0):
                self._update(identifier, state, detail, result, code)
            else:
                self._journal.navigation_stopped(identifier)
                self._release_requests(identifier, row)
                self._update(identifier, 'paused', 'paused: navigation stopped; waiting for safety recovery',
                             code='navigation_stopped')
            return
        self._update(identifier, state, detail, result, code)

    def _lookup_stop_receipt(self, row, now):
        identifier, capability, executor_id = row['id'], row['capability'], row['server_id']
        client = self._stop_clients.get(capability)
        if client is None or not executor_id or not row['dispatched']:
            return
        key = ('stop', identifier)
        age = now - self._queried.get(key, 0.)
        if key in self._pending and age >= 3.0:
            pending = self._pending.pop(key)
            client.remove_pending_request(pending)
            pending.cancel()
        if key in self._pending or age < 1.0 or not client.service_is_ready():
            return
        request = GetExecutionStop.Request(goal_id=list(row['goal_id']), executor_id=executor_id)
        try:
            future = client.call_async(request)
        except RuntimeError as error:
            self.get_logger().warning(f'stop receipt request unavailable: {error}', throttle_duration_sec=5)
            return
        self._queried[key], self._pending[key] = now, future
        future.add_done_callback(lambda done: self._queue_reply('stop', row, done, executor_id))

    def _received_stop(self, identifier, future, executor_id):
        key = ('stop', identifier)
        if future.cancelled() or self._pending.get(key) is not future:
            return
        self._pending.pop(key)
        row = self._row(identifier)
        capability = row['capability']
        if row['state'] in TERMINAL or row['server_id'] != executor_id:
            return
        try:
            response = future.result()
        except (RuntimeError, OSError) as error:
            self.get_logger().warning(f'stop receipt unconfirmed: {error}', throttle_duration_sec=5)
            return
        proofs = {field: getattr(response, field) for field in CAPABILITIES[capability]['stop_fields']}
        if response.finished is not True or not all(value is True for value in proofs.values()):
            return
        result = json.loads(row['result'])
        if response.native_state in TERMINAL and response.result_json:
            try:
                payload = json.loads(response.result_json)
                if not isinstance(payload, dict):
                    raise ValueError('native result must be an object')
                native = CAPABILITIES[capability].get('result', dict)(payload)
                json.dumps(native, allow_nan=False)
                result.update(native, native_state=response.native_state)
            except (ValueError, TypeError, KeyError, RecursionError) as error:
                self.get_logger().warning(f'retained result invalid for {identifier}: {error}')
        result.update(proofs, stop_receipt={'goal_id': bytes(row['goal_id']).hex(), 'executor_id': executor_id})
        if capability in ARM_SCOPED:
            self._update(identifier, 'unknown', f'{capability} ended; awaiting controller scope stop',
                         {**result, 'arm_parent_terminal': True}, 'arm_stop_unconfirmed')
            self._publish_resources()
            return
        self._finish_stop_receipt(row, {**result, 'termination_confirmed': True})

    def _lookup_arm_stop(self, row, now):
        result = json.loads(row['result'])
        if result.get('arm_parent_terminal') is not True:
            return
        if result.get('native_state') not in TERMINAL and now - self._terminal_seen.setdefault(row['id'], now) < 3.0:
            return
        identifier, goal = row['id'], bytes(row['goal_id'])
        key = ('arm_stop', identifier)
        age = now - self._queried.get(key, 0.)
        if key in self._pending and age >= 3.0:
            future = self._pending.pop(key)
            self._arm_stop_client.remove_pending_request(future)
            future.cancel()
        if key in self._pending or age < 1.0 or not self._arm_stop_client.service_is_ready():
            return
        request = GetExecutionStop.Request(goal_id=list(goal), executor_id=goal.hex())
        self._queried[key] = now
        try:
            future = self._arm_stop_client.call_async(request)
        except RuntimeError as error:
            self.get_logger().warning(f'arm scope proof unavailable: {error}', throttle_duration_sec=5)
            return
        self._pending[key] = future
        future.add_done_callback(lambda done: self._queue_reply('arm_stop', row, done, goal.hex()))

    def _received_arm_stop(self, identifier, future, scope_id):
        key = ('arm_stop', identifier)
        if future.cancelled() or self._pending.get(key) is not future:
            return
        self._pending.pop(key)
        row = self._row(identifier)
        result = json.loads(row['result'])
        if (row['state'] in TERMINAL or bytes(row['goal_id']).hex() != scope_id
                or result.get('arm_parent_terminal') is not True):
            return
        try:
            response = future.result()
        except (RuntimeError, OSError) as error:
            self.get_logger().warning(f'arm scope proof unconfirmed: {error}', throttle_duration_sec=5)
            return
        if response.finished is not True or response.arm_stopped is not True:
            return
        if response.child_goal_ids:
            try:
                children = [bytes.fromhex(child) for child in response.child_goal_ids]
            except ValueError:
                return
            if any(len(child) != 16 for child in children):
                return
            self._children.confirm_stopped(CONTROLLER_ACTION, children)
        if row['capability'] == 'skill' and result.get('base_stopped') is not True:
            now = time.monotonic()
            verified_after = self._base_stop_since.setdefault(identifier, now)
            if not self._rmf_stop_confirmed(verified_after, now):
                return
            result['base_stopped'] = True
        result.update(arm_stopped=True, termination_confirmed=True, arm_scope_id=scope_id)
        self._finish_stop_receipt(row, result)

    def _finish_stop_receipt(self, row, result):
        identifier, capability = row['id'], row['capability']
        # This receipt proves termination. A missing native outcome stays unknown.
        native_state = result.pop('native_state', None)
        if native_state not in TERMINAL:
            result['outcome_known'] = False
            self._update(identifier, 'failed', 'executor confirmed stop; native outcome unavailable', result,
                         'outcome_unknown')
            return
        if native_state == 'succeeded' and (result.get('complete') is False or result.get('error_code', 0)):
            native_state = 'failed'
        if native_state == 'succeeded' and result.get('final_joints') is None and capability in FINAL_JOINT_GROUPS:
            measured = measured_final_joints(self._measured, FINAL_JOINT_GROUPS[capability])
            if measured is not None:
                result.update(final_joints=measured, final_joints_source='joint_states')
        state, code = native_state, reason_code(capability, native_state, result)
        if row['cancel_requested'] == 2:
            state, code = 'failed', 'budget_exhausted'
        self._update(identifier, state, 'executor confirmed stop after its terminal result', result, code)

    def _delivery_failed(self, identifier, error):
        self.get_logger().error(f'task acceptance unconfirmed: {error}')
        self._recovering.add(identifier)
        self._update(identifier, 'unknown', 'action acceptance unconfirmed; not resubmitted',
                     code='acceptance_unconfirmed')

    def _accepted(self, identifier, future):
        self._pending.pop(('send', identifier), None)
        if self._row(identifier)['state'] in TERMINAL:
            return
        try:
            accepted = future.result().accepted
        except Exception as error:
            self._delivery_failed(identifier, error)
            return
        if not accepted:
            # A rejected goal never executed, so it left nothing to compensate.
            self._update(identifier, 'failed', 'ROS action server rejected the goal', {'goal_rejected': True},
                         'goal_rejected')
            return
        row = self._row(identifier)
        if row['state'] != 'unknown' and not row['cancel_requested'] and identifier not in self._pausing:
            self._update(identifier, 'running', 'ROS action accepted')
        self._lookup_result(self._row(identifier))

    def _canceled(self, identifier, future, server_id=''):
        if future.cancelled():
            return
        key = ('cancel', identifier)
        if self._pending.get(key) is future:
            self._pending.pop(key)
        if self._row(identifier)['state'] in TERMINAL:
            return
        try:
            reply = future.result()
            if (server_id and reply.return_code == CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID
                    and self._server_id(self._row(identifier)['capability']) == server_id):
                self._unknown_cancels[identifier] = server_id
            if reply.return_code:
                self.get_logger().warning(f'task cancellation returned {reply.return_code}; terminal result still required', throttle_duration_sec=5)
        except Exception as error:
            self.get_logger().error(f'task cancellation unconfirmed: {error}')

    def _dispatch(self, row, now):
        identifier, capability = row['id'], row['capability']
        if capability == 'navigate' and self._base_authority != 'gateway':
            self._update(identifier, 'failed', 'Nav2 submission unavailable under this base authority',
                         code='capability_disabled')
            return
        try:
            requested = json.loads(row['parameters'])
            if not isinstance(requested, dict):
                raise ValueError('stored parameters must be an object')
        except (ValueError, TypeError, RecursionError) as error:
            self._update(identifier, 'failed', f'cannot read stored parameters: {error}', code='executor_error')
            return
        if time.time() >= requested.get('deadline_unix_sec', math.inf):
            self._update(identifier, 'failed', 'task deadline reached before dispatch', code='budget_exhausted')
            return
        goal_id = UUID(uuid=list(row['goal_id']))
        if not self._enabled[capability]:
            self._update(identifier, 'failed', 'capability disabled by this deployment profile before submission',
                         code='capability_disabled')
            return
        if CAPABILITIES[capability].get('native'):
            self._execute_capture(row)
            return
        if any(self._observed.values()) or self._children.busy():
            return
        if capability == 'navigate':
            self._owner.publish(goal_id)
            if not (self._guard[0] and now - self._guard[1] < 1.0
                    and self._ack[0] == row['goal_id'] and now - self._ack[1] < 1.0):
                return
        if capability in ARM_SCOPED:
            if self._arm_ack[0] != row['goal_id'] or now - self._arm_ack[1] >= 1.0:
                return
        client = self._action_clients[capability]
        if not client.server_is_ready():
            return
        declared = CAPABILITIES[capability]['schema']['properties']
        try:
            # Admission fixes the target pose. Derived targets must corroborate it at dispatch.
            effective = json.loads(row['result']).get('_task', {}).get('effective_parameters')
            parameters = (requested if effective is None else
                          {name: value for name, value in effective.items() if name in declared})
            goal = task_goal(capability, parameters)
        except (KeyError, ValueError, TypeError) as error:
            self._update(identifier, 'failed', f'cannot dispatch stored parameters: {error}', code='executor_error')
            return
        if capability == 'navigate':
            cause = self._navigation.cause(now)
            if cause:
                self._update(identifier, 'paused', f'paused: {cause[1]}', code=cause[0])
                return
            if row['remaining_sec'] is None:
                self._journal.navigation_budget(identifier, self._timeout)
        if capability == 'arm_jog':
            try:
                CAPABILITIES[capability]['check'](self, requested)
            except Refused as error:
                self._update(identifier, 'failed', str(error), code=error.code)
                return
        server_id = self._server_id(capability)
        if not server_id:
            return
        if capability == 'navigate' and 'place' in requested:
            try:
                self._check_navigation(requested)
            except Refused as error:
                self._update(identifier, 'failed', str(error), code=error.code)
                return
        if capability == 'navigate' and 'target' in requested:
            try:
                self._check_target_dispatch(requested['target'], effective)
            except Refused as error:
                self._update(identifier, 'failed', str(error), code=error.code)
                return
            now = time.monotonic()
            if time.time() >= requested.get('deadline_unix_sec', math.inf):
                self._update(identifier, 'failed', 'task deadline reached before dispatch', code='budget_exhausted')
                return
            # Re-evaluate the native guard after waiting for the current target evidence.
            if not (self._guard[0] and now - self._guard[1] < 1.0 and self._ack[0] == row['goal_id']
                    and now - self._ack[1] < 1.0 and not self._children.busy() and not any(self._observed.values())):
                return
            if self._navigation.cause(now) or self._server_id(capability) != server_id:
                return
        self._journal.mark_dispatched(identifier, server_id)
        self._sent.add(identifier)
        self._started[identifier] = now
        admitted = self._admitted_at.pop(identifier, None)
        if admitted is not None:
            self._budget.record('queue', now - admitted)
        self._dispatched_at.setdefault(identifier, now)
        try:
            future = client.send_goal_async(goal, goal_uuid=goal_id)
        except Exception as error:
            self._delivery_failed(identifier, error)
            return
        self._pending[('send', identifier)] = future
        future.add_done_callback(lambda done: self._queue_reply('accepted', row, done))

    def _tick(self):
        while True:
            try:
                reply = self._replies.get_nowait()
            except Empty:
                break
            kind, identifier, goal_id, server_id, future = reply
            if self._row(identifier)['goal_id'] != goal_id:
                # A reply for a superseded attempt is recorded as evidence, never applied as state.
                self._journal.event(identifier, 'late_reply', {'kind': kind, 'goal_id': bytes(goal_id).hex()})
                continue
            if kind == 'accepted':
                self._accepted(identifier, future)
            else:
                {'result': self._result, 'canceled': self._canceled, 'stop': self._received_stop,
                 'arm_stop': self._received_arm_stop}[kind](
                    identifier, future, server_id)
        now = time.monotonic()
        for row in self._active():
            identifier, capability = row['id'], row['capability']
            goal_id = UUID(uuid=list(row['goal_id']))
            if capability == 'navigate':
                backend = self._navigation_backend(row)
                if backend == 'rmf':
                    if self._rmf_tasks.advance(row, now, self._rmf, self._enabled[capability]):
                        self._live.add(identifier)
                    continue
                if backend != 'nav2':
                    self._update(identifier, 'unknown', 'navigation executor identity unproven; reservation retained',
                                 code='executor_owner_unknown')
                    continue
            if capability == 'navigate' and not row['cancel_requested']:
                metadata = json.loads(row['result']).get('_task', {})
                limits = metadata.get('parameters', {})
                expired = time.time() >= limits.get('deadline_unix_sec', math.inf)
                origin = metadata.get('odometry_origin')
                if origin:
                    meter = self._distance.status()
                    expired = expired or not meter['ready'] or meter['epoch'] != origin['epoch'] or (
                        meter['meters'] - origin['meters'] >= limits['max_travel_m'] - TRAVEL_STOP_RESERVE_M)
                if expired:
                    self._journal.request_cancel(identifier, reason=2)
                    self._update(identifier, 'canceling', 'bounded navigation budget or telemetry lost; awaiting terminal ROS result')
                    row = self._row(identifier)
            if self._reconcile(row, now):
                continue
            if row['state'] == 'unknown':
                self._lookup_stop_receipt(row, now)
            if capability in ('explore', 'search') and self._recover_base_scope(row, now):
                continue
            if capability in ARM_SCOPED:
                self._lookup_arm_stop(row, now)
            # Result calls wait through execution; only expire after observed termination.
            for kind in ('cancel', 'result'):
                key = (kind, identifier)
                since = self._queried.get(key, now) if kind == 'cancel' else self._terminal_seen.get(identifier, now)
                if key in self._pending and now - since >= 3.0:
                    future = self._pending.pop(key)
                    client = self._cancel_clients[capability] if kind == 'cancel' else self._result_clients[capability]
                    client.remove_pending_request(future)
                    future.cancel()
                    if kind == 'result':
                        self._terminal_seen[identifier] = now
            if identifier in self._terminal_seen:
                self._lookup_result(row)
            if row['navigation_stopped']:
                if row['cancel_requested']:
                    self._update(identifier, 'canceled', 'canceled after confirmed navigation stop',
                                 code='budget_exhausted' if row['cancel_requested'] == 2 else 'canceled')
                elif not self._navigation.cause(now) and not any(self._observed.values()) and not self._children.busy():
                    self._release_requests(identifier, row)
                    self._journal.resume_navigation(identifier, bytes(owned_goal_id().uuid))
                    self._dispatch(self._row(identifier), now)
                continue
            if identifier in self._recovering:
                # Never revive a potentially expired Nav2 ownership lease after a crash.
                self._lookup_result(row)
            elif identifier not in self._sent:
                if row['cancel_requested']:
                    self._update(identifier, 'canceled', 'canceled before action submission',
                                 code='budget_exhausted' if row['cancel_requested'] == 2 else 'canceled_before_dispatch')
                    continue
                self._dispatch(row, now)
            elif capability == 'navigate' and not row['cancel_requested']:
                self._navigation_tick(row, now)
            row = self._row(identifier)
            if row['state'] in TERMINAL:
                continue
            if capability not in self._cancel_clients:
                continue
            if row['cancel_requested'] or identifier in self._pausing or identifier in self._unknown_results:
                client = self._cancel_clients[capability]
                key = ('cancel', identifier)
                if (key not in self._pending and client.service_is_ready()
                        and now - self._queried.get(key, 0.0) >= 1.0):
                    request = CancelGoal.Request()
                    request.goal_info.goal_id = goal_id
                    server_id = self._server_id(capability)
                    future = client.call_async(request)
                    self._queried[key] = now
                    self._pending[key] = future
                    future.add_done_callback(lambda done, task=row, server=server_id: self._queue_reply('canceled', task, done, server))
                self._lookup_result(row)

    def _recover_base_scope(self, row, now):
        """Reconcile a lost composite result after its parent and native navigation have ended."""
        identifier = row['id']
        result = json.loads(row['result'])
        if result.get('base_parent_terminal') is not True:
            return False
        verified_after = self._base_stop_since.setdefault(identifier, now)
        if (now - verified_after < 3.0 or not self._guard[0] or now - self._guard[1] >= 1.0
                or not self._rmf_stop_confirmed(verified_after, now)
                or self._observed['explore'] or self._observed['search']):
            return False
        # Preserve existing typed outcomes when the parent actually returned one.
        result.update(navigation_stopped=True, termination_confirmed=True)
        self._finish_stop_receipt(row, result)
        return True

    def _reconcile(self, row, now):
        identifier, capability = row['id'], row['capability']
        original = row['server_id']
        current = self._unknown_results.get(identifier, '')
        if not original or not current or self._unknown_cancels.get(identifier) != current:
            return False
        replaced = original != current
        # A composite executor can return while its child is still stopping. Neither an empty
        # action cache nor the gateway's independent base lease proves that child's termination.
        if capability in ('explore', 'search'):
            if not replaced or self._server_id(capability) != current:
                return False
            self._observed[capability].discard(row['goal_id'])
            result = json.loads(row['result'])
            if result.get('base_parent_terminal') is not True:
                self._update(identifier, 'unknown', 'original executor replaced and goal absent; checking native stop',
                             {**result, 'base_parent_terminal': True}, 'navigation_stop_unconfirmed')
            return self._recover_base_scope(self._row(identifier), now)
        if capability in ('skill', 'arm_jog') and replaced and self._server_id(capability) == current:
            self._observed[capability].discard(row['goal_id'])
            result = json.loads(row['result'])
            if result.get('arm_parent_terminal') is not True:
                self._update(identifier, 'unknown', f'{capability} executor replaced; sealing its controller scope',
                             {**result, 'arm_parent_terminal': True}, 'arm_stop_unconfirmed')
                self._publish_resources()
            return False
        if capability in ARM_SCOPED or CAPABILITIES[capability].get('stop_fields'):
            return False
        # An original server can only deny a goal after the sender is gone. Direct navigation
        # additionally relies on its independent owner guard and a replacement Nav2 server.
        if not replaced and (capability == 'navigate' or identifier in self._sent):
            return False
        # Let the independent guard expire an orphan's lease before clearing uncertainty.
        if now - self._unknown_since.get(identifier, now) < 3.0:
            return False
        if self._server_id(capability) != current:
            return False
        # The replacement server denied this goal; its old latched status is obsolete.
        self._observed[capability].discard(row['goal_id'])
        if any(self._observed.values()) or self._children.busy():
            return False
        if not self._guard[0] or now - self._guard[1] >= 1.0:
            return False
        detail = ('action server restarted; goal absent and owned navigation stopped; outcome unavailable' if replaced
                  else 'action server has no such goal after a gateway restart; outcome unavailable')
        if row['cancel_requested'] == 2:
            detail = f'navigation deadline reached; {detail}'
        self._update(identifier, 'failed', detail, {'outcome_known': False, 'termination_confirmed': True},
                     'outcome_unknown')
        return True

    def _server_id(self, capability):
        return server_instance(self, CAPABILITIES[capability]['action'][0])

    def _queue_reply(self, kind, row, future, server_id=''):
        self._replies.put((kind, row['id'], row['goal_id'], server_id, future))

    def _navigation_tick(self, row, now):
        identifier = row['id']
        cause = self._navigation.cause(now)
        previous = self._started.get(identifier, now)
        self._started[identifier] = now
        remaining = row['remaining_sec']
        if not cause and identifier not in self._pausing:
            remaining -= max(0.0, now - previous)
            self._journal.navigation_budget(identifier, remaining)
        if remaining <= 0:
            self._journal.request_cancel(identifier, reason=2)
            self._update(identifier, 'canceling', 'navigation deadline reached; awaiting terminal ROS result')
            return
        if identifier in self._pausing and now - self._pause_started[identifier] >= 3.0:
            self._recovering.add(identifier)
            self._update(identifier, 'unknown', 'navigation pause stop unconfirmed; ownership lease no longer renewed',
                         code='pause_stop_unconfirmed')
            return
        self._owner.publish(UUID(uuid=list(row['goal_id'])))
        if cause or identifier in self._pausing:
            if identifier not in self._pausing:
                self._journal.request_navigation_pause(identifier)
            self._pause_started.setdefault(identifier, now)
            self._pausing.add(identifier)
            code, text = cause or ('awaiting_navigation_stop', 'awaiting confirmed navigation stop')
            self._update(identifier, 'paused', f'paused: {text}', code=code)

    def _gripper_model(self):
        """The claw's named positions and limits as MoveIt holds them: the SRDF and joint limits, calibrated."""
        states, limits = dict(GRIPPER_STATES), JOINT_LIMITS[GRIPPER_JOINT]
        calibration = Path(self.get_parameter('arm_calibration_file').value).expanduser()
        if not calibration.is_file():
            return states, limits
        parameters = {'robot_description_semantic': SRDF.read_text(), 'robot_description_planning': {
            'joint_limits': {GRIPPER_JOINT: dict(zip(('min_position', 'max_position'), limits))}}}
        try:
            # Only a calibrated physical arm needs MoveIt's configuration tools; without them or with
            # a calibration MoveIt would reject, the claw is unavailable and nothing else is affected.
            from lekiwi_rmf.moveit_config import apply_gripper_calibration
            apply_gripper_calibration(parameters, calibration)
        except (ImportError, ValueError) as error:
            self.get_logger().error(f'gripper unavailable: {error}')
            self._enabled['gripper'] = False
            return states, limits
        configured = parameters['robot_description_planning']['joint_limits'][GRIPPER_JOINT]
        return ({name: joints[GRIPPER_JOINT] for name, joints in
                 group_states(parameters['robot_description_semantic'])[GRIPPER_GROUP].items()},
                (configured['min_position'], configured['max_position']))

    def _resolver_setup(self):
        """A second node, spun only while a navigation target is being resolved.

        A service callback cannot wait on this node's own executor, and the map, the transforms and
        the spatial query are needed only then, so between requests they cost nothing.
        """
        self._resolver = rclpy.create_node('robot_tasks_resolver', context=self.context,
                                           use_global_arguments=False, start_parameter_services=False)
        self._resolver_executor = SingleThreadedExecutor(context=self.context)
        self._resolver_executor.add_node(self._resolver)
        self._spatial = self._resolver.create_client(QuerySpatial, SPATIAL_SERVICE)
        self._objects = self._resolver.create_client(QuerySpatial, OBJECTS_SERVICE)
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self._resolver)
        self._map = None
        self._resolver.create_subscription(OccupancyGrid, '/map', lambda message: setattr(self, '_map', message),
                                           QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # A standoff pose is admitted with the explorer's own tracked clearance and the footprint Nav2 runs.
        explorer = yaml.safe_load((config_directory() / 'exploration.yaml').read_text())['robot_explorer']['ros__parameters']
        self._standoff = {name: explorer[name] for name in ('clearance_m', 'free_threshold', 'max_map_cells',
                                                           'data_timeout_sec')}
        try:
            self._footprint, _, self._region_margin = load_navigation_footprint(
                Path(self.get_parameter('navigation_params_file').value).expanduser())
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
            self.get_logger().error(f'point targets unavailable: {error}')
            # Without the body's stopping margin the explorer alone refuses a region out of its reach.
            self._footprint, self._region_margin = None, 0.0

    def _resolve(self, ready, wait_sec=1.0):
        """Spin the resolver until `ready()` gives a value; None when the wait ends first."""
        deadline = time.monotonic() + wait_sec
        while True:
            value = ready()
            if value is not None or time.monotonic() >= deadline:
                return value
            self._resolver_executor.spin_once(timeout_sec=0.05)

    def target_kinds(self):
        point = self._footprint is not None and self._resolver.count_publishers('/map') > 0
        return {'pose': {'available': True},
                'anchored': {'available': self._spatial.service_is_ready(), 'service': SPATIAL_SERVICE},
                'point': {'available': point, 'map': '/map'},
                'object': {'available': point and self._objects.service_is_ready(), 'service': OBJECTS_SERVICE,
                           'map': '/map', 'max_sigma_ratio': self._sigma_ratio, 'max_age_sec': self._object_target_age}}

    def resolve_target(self, target):
        """The map pose a navigation target stands for now, and how it was found; one method per kind."""
        kind = next(name for name in ('anchored', 'point', 'object') if name in target)
        x, y, yaw, resolved = getattr(self, f'_target_{kind}')(target)
        return {'x': x, 'y': y, 'yaw': yaw, 'resolved': {'target': kind, **resolved}}

    def _query(self, client, request, name, condition, field):
        """One bounded JSON query of a spatial-memory service; refused when it does not answer in time."""
        unavailable = Refused('precondition_failed', f'{name} is not answering', retryable=True,
                              next_condition=condition, field=field)
        if not client.service_is_ready():
            raise unavailable
        future = client.call_async(QuerySpatial.Request(request_json=json.dumps(request, allow_nan=False)))
        reply = self._resolve(lambda: future.result() if future.done() else None)
        if reply is None:
            client.remove_pending_request(future)
            raise unavailable
        if not reply.success:
            raise Refused('precondition_failed', f'{name} refused the query: {reply.detail}', field=field)
        try:
            answer = json.loads(reply.response_json)
        except (ValueError, RecursionError) as error:
            raise Refused('precondition_failed', f'{name} returned invalid JSON', next_condition='fix_deployment',
                          field=field) from error
        if not isinstance(answer, dict):
            raise Refused('precondition_failed', f'{name} returned a non-object', next_condition='fix_deployment', field=field)
        return answer

    def _spatial_query(self, request):
        return self._query(self._spatial, request, 'spatial memory', 'wait_spatial_memory', 'target.anchored')

    def _target_anchored(self, target):
        """A pose remembered under an earlier map revision, carried by its anchor into the current one."""
        anchored = target['anchored']
        current = self._spatial_query({'op': 'current'})
        if not current.get('ready'):
            raise Refused('precondition_failed', f'no current map revision: {current.get("reason")}', retryable=True,
                          next_condition='needs_map', field='target.anchored')
        pose, revision = anchored['map_pose'], current['revision']
        yaw = pose.get('yaw', 0.0)
        capture = {**{name: anchored[name] for name in ('site_ref', 'map_ref', 'revision')},
                   'pose': {'t': [pose['x'], pose['y'], 0.0], 'q': [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]}}
        # Naming the current revision as the target refuses a pose from a map the robot is not in.
        result = self._spatial_query({'op': 'project', 'items': [{'id': 'target', 'map_pose': capture}],
                                      'target': {name: revision[name] for name in ('map_ref', 'revision')}})['items'][0]
        if not result['ok']:
            code = result['code'] if result['code'] in ('site_mismatch', 'map_unaligned', 'revision_unknown') \
                else 'precondition_failed'
            raise Refused(code, f'the anchored pose has no place in the current map: {result["detail"]}',
                          next_condition='refresh_reference', field='target.anchored', spatial_code=result['code'])
        (x, y, _), (qx, qy, qz, qw) = result['camera_pose']['t'], result['camera_pose']['q']
        return x, y, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)), {
            name: result[name] for name in ('site_ref', 'map_ref', 'revision', 'capture_revision', 'method', 'shift_m')}

    def _robot_position(self):
        try:
            transform = self._tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return None
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
        t = transform.transform.translation
        if not -0.3 <= age <= self._standoff['data_timeout_sec'] or not (math.isfinite(t.x) and math.isfinite(t.y)):
            return None
        return t.x, t.y

    def map_position(self, field, advice=''):
        """The robot's fresh position in the map, for a parameter that names a place in it."""
        # Take what queued up since the last request first: the newest map and transforms.
        self._resolve(lambda: None, wait_sec=0.1)
        robot = self._resolve(self._robot_position)
        if robot is None:
            raise Refused('precondition_failed', 'the robot has no fresh pose in the map' + advice, retryable=True,
                          next_condition='needs_localization', field=field)
        return robot

    def _target_point(self, target):
        return self._approach((target['point']['x'], target['point']['y']),
                              target.get('standoff_m', DEFAULT_STANDOFF_M), 'target.point', 'target.standoff_m')

    def _target_object(self, target):
        """Near an object-map entry and facing it: the point target of its last observed estimate."""
        identifier = target['object']['object_id']
        standoff = target['object'].get('standoff_m', DEFAULT_STANDOFF_M)

        point, resolved = self._object_point(identifier, standoff)
        x, y, yaw, approach = self._approach(point, standoff, 'target.object', 'target.object.standoff_m')
        return x, y, yaw, {**approach, **resolved}

    def _object_point(self, identifier, standoff):
        answer = self._query(self._objects, {'object_id': identifier, 'limit': 1}, 'the object map',
                             'wait_object_map', 'target.object')
        now = self.get_clock().now().nanoseconds / 1e9
        return object_standoff_target(answer, identifier, standoff, self._sigma_ratio,
                                      now, self._object_target_age)

    def _check_target_dispatch(self, target, effective):
        if 'object' in target:
            self._check_object_dispatch(target['object'], effective)
            return
        live = self.resolve_target(target)
        if (effective is None or math.dist((live['x'], live['y']), (effective['x'], effective['y'])) > 1e-5
                or abs(math.remainder(live['yaw'] - effective['yaw'], math.tau)) > 1e-5
                or ('anchored' in target and any(live['resolved'][key] != effective['resolved'][key]
                                                for key in ('site_ref', 'map_ref', 'revision')))):
            raise Refused('precondition_failed', 'current map no longer corroborates the admitted navigation target',
                          retryable=True, next_condition='refresh_reference', field='target')

    def _check_object_dispatch(self, target, effective):
        standoff = target.get('standoff_m', DEFAULT_STANDOFF_M)
        point, live = self._object_point(target['object_id'], standoff)
        now = self.get_clock().now().nanoseconds / 1e9
        try:
            admitted = effective['resolved']
            metric, latest = admitted['metric_observation'], live['metric_observation']
            valid = (all(live[key] == admitted[key] for key in ('site_ref', 'map_ref', 'revision', 'object_id'))
                     and all(metric[key] == latest[key] for key in ('model_sha256', 'profile_revision', 'camera_id'))
                     and -0.3 <= now - metric['stamp_unix_sec'] <= self._object_target_age
                     and live['sigma_m'] + math.dist(point, admitted['point']) <= self._sigma_ratio * standoff)
        except (KeyError, TypeError, ValueError):
            valid = False
        if not valid:
            raise Refused('precondition_failed', 'object evidence no longer supports the admitted navigation target',
                          retryable=True, next_condition='refresh_reference', field='target.object')

    def _approach(self, point, standoff, field, standoff_field):
        """Near a map point and facing it: a clear, known standoff pose, the one nearest the robot."""
        if self._footprint is None:
            raise Refused('capability_unavailable', 'point targets need the Nav2 footprint of this deployment',
                          next_condition='fix_deployment', field=field)
        robot = self.map_position(field)
        try:
            grid = map_geometry(self._resolve(lambda: self._map), self._standoff['max_map_cells'])
        except (AttributeError, ValueError) as error:
            raise Refused('precondition_failed', f'no usable occupancy map: {error}', retryable=True,
                          next_condition='needs_map', field=field) from error
        try:
            x, y, yaw = approach_pose(*grid, point, standoff, robot, clearance=self._standoff['clearance_m'],
                                      footprint=self._footprint, free_threshold=self._standoff['free_threshold'])
        except NoStandoff as error:
            raise Refused('precondition_failed', f'no standoff pose {standoff} m from the point: {error}',
                          retryable=error.unmapped, next_condition='needs_map' if error.unmapped else 'change_standoff',
                          field=field if error.unmapped else standoff_field) from error
        return x, y, yaw, {'point': list(point), 'standoff_m': standoff, 'robot': list(robot)}

    def destroy_node(self):
        for client in set(self._action_clients.values()):
            client.destroy()
        self._resolver_executor.shutdown()
        self._resolver.destroy_node()
        self._journal.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TaskGateway()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
