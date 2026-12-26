"""Managed task contracts and their native ROS goal/result adapters."""

import json
import math
import re
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from nav2_msgs.action import NavigateToPose
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from lekiwi_rmf.action import Explore, RunSkill, Search
from lekiwi_rmf.arm_trajectory import ARM_JOINTS, JOINT_LIMITS, STOP_UNCONFIRMED
from lekiwi_rmf.coverage_search import INCAPABLE_CODES
from lekiwi_rmf.exploration import region_in_reach, task_limits
from lekiwi_rmf.motion_constraints import GRIPPER_GROUP, GRIPPER_JOINT, GROUP, group_states
from lekiwi_rmf.navigation_distance import TRAVEL_STOP_RESERVE_M
from lekiwi_rmf.navigation_pause import CODES as NAVIGATION_PAUSE_CODES
from lekiwi_rmf.navigation_targets import DEFAULT_STANDOFF_M, MAX_STANDOFF_M, MIN_STANDOFF_M
from lekiwi_rmf.object_cameras import camera_bindings, config_directory
from lekiwi_rmf.perception_query import limits as query_limits, recognizer_pairs
from lekiwi_rmf.rmf_navigation import name_for_pose
from lekiwi_rmf.skills import KINDS, SKILL_ID, SKILL_STOP_FIELDS, SKILL_VERSION_MAX, UNDECLARED_EFFECTS, skill_stop_proofs
from lekiwi_rmf.task_capture import CAMERAS as CAPTURE_CAMERAS
from lekiwi_rmf.task_journal import Refused


# The arm planning group: a reach moves these joints and holds the gripper where it is.
REACH_JOINTS = tuple(name for name in ARM_JOINTS if name != GRIPPER_JOINT)
# MoveIt's simple controller manager leaves `executed_trajectory` empty, so a finished arm task
# reports the measured pose instead. A sample older than this cannot describe the end state.
FINAL_JOINT_GROUPS = {'reach': REACH_JOINTS, 'gripper': (GRIPPER_JOINT,)}
MEASURED_JOINT_MAX_AGE_SEC = 1.0
# Named targets are MoveIt's own SRDF group states, never a second table.
SRDF = config_directory() / 'lekiwi.srdf'
ARM_STATES = {name: joints for name, joints in group_states(SRDF.read_text()).get(GROUP, {}).items()
              if set(joints) == set(REACH_JOINTS)}
GRIPPER_STATES = {name: joints[GRIPPER_JOINT]
                  for name, joints in group_states(SRDF.read_text()).get(GRIPPER_GROUP, {}).items()}
MOTION_SERVICE = '/robot/motion/solve'
SPATIAL_SERVICE = '/robot/spatial/query'
OBJECTS_SERVICE = '/robot/objects/query'
# The most entries one object query returns, newest sighting first.
SEARCH_LIMITS = ('max_duration_sec', 'max_travel_m')
TASK_PARAMETER_BYTES = 4096

# Stable `reason_code` values beside the readable detail. Every capability can end with the
# terminal ones; a capability adds its executor's own under `reasons`.
TERMINAL_CODES = ('succeeded', 'canceled', 'canceled_before_dispatch', 'goal_rejected', 'capability_disabled',
                  'executor_error', 'executor_aborted', 'incomplete', 'outcome_unknown')
PAUSE_CODES = (*NAVIGATION_PAUSE_CODES, 'awaiting_navigation_stop', 'navigation_stopped', 'executor_paused')
STOP_UNCONFIRMED_CODES = ('arm_stop_unconfirmed', 'base_stop_unconfirmed', 'navigation_stop_unconfirmed')
UNKNOWN_CODES = ('result_unconfirmed', 'acceptance_unconfirmed', 'pause_stop_unconfirmed', 'executor_owner_unknown',
                 *STOP_UNCONFIRMED_CODES)


def check_value(spec, value, field, now=None):
    """Enforce exactly what a parameter descriptor states; the manifest publishes the same descriptor."""
    kind = spec['type']
    if kind == 'object':
        if not isinstance(value, dict):
            raise Refused('invalid_request', f'{field} must be an object', field=field)
        if 'properties' in spec:
            check_object(spec, value, f'{field}.', now)
        return
    if kind == 'recognizer_pairs':
        try:
            recognizer_pairs(value)
        except ValueError as error:
            raise Refused('invalid_request', str(error), field=field) from error
        return
    valid = {'boolean': type(value) is bool, 'integer': type(value) is int, 'string': isinstance(value, str),
             'number': type(value) in (float, int) and math.isfinite(value)}[kind]
    if not valid:
        raise Refused('invalid_request', f'{field} must be a {"finite " * (kind == "number")}{kind}', field=field)
    if kind == 'string':
        # Lengths count the text with its whitespace collapsed; a pattern matches the whole string.
        length = len(' '.join(value.split()))
        if not spec.get('min_length', 0) <= length <= spec.get('max_length', math.inf):
            raise Refused('invalid_request', f'{field} must have {spec.get("min_length", 0)}..'
                          f'{spec.get("max_length")} characters', field=field)
        if 'pattern' in spec and not re.fullmatch(spec['pattern'], value):
            raise Refused('invalid_request', f'{field} must match {spec["pattern"]}', field=field)
    elif kind != 'boolean':
        if (value < spec.get('min', -math.inf) or value > spec.get('max', math.inf)
                or value <= spec.get('exclusive_min', -math.inf)):
            lower = f'({spec["exclusive_min"]}' if 'exclusive_min' in spec else f'[{spec.get("min", "-inf")}'
            raise Refused('invalid_request', f'{field} must be within {lower}, {spec.get("max", "inf")}]'
                          f'{" " + spec["unit"] if "unit" in spec else ""}', field=field)
        if now is not None and 'max_ahead_sec' in spec and not now < value <= now + spec['max_ahead_sec']:
            raise Refused('precondition_failed', f'{field} must be within the next {spec["max_ahead_sec"]} seconds',
                          field=field)
    if 'enum' in spec and value not in spec['enum']:
        raise Refused('invalid_request', f'{field} must be one of {spec["enum"]}', field=field)


def check_object(spec, values, prefix='', now=None):
    """An object's fields, its `alternatives` (exactly one group of fields) and its `excludes`."""
    properties = spec['properties']
    unknown = sorted(set(values) - set(properties))
    if unknown:
        raise Refused('invalid_request', f'unknown parameter {prefix}{unknown[0]}; accepted: {list(properties)}',
                      field=f'{prefix}{unknown[0]}')
    for name, item in properties.items():
        if name in values:
            check_value(item, values[name], f'{prefix}{name}', now)
        elif item.get('required'):
            raise Refused('invalid_request', f'{prefix}{name} is required', field=f'{prefix}{name}')
    for names in spec.get('together', ()):
        if any(name in values for name in names) and not all(name in values for name in names):
            missing = next(name for name in names if name not in values)
            raise Refused('invalid_request', f'{", ".join(names)} must be supplied together', field=f'{prefix}{missing}')
    alternatives = spec.get('alternatives')
    if alternatives:
        given = [item for item in alternatives
                 if any(name in values for name in (*item['required'], *item.get('optional', ())))]
        if len(given) != 1 or not set(given[0]['required']) <= values.keys():
            choices = ' or '.join('{' + ', '.join(item['required']) + '}' for item in alternatives)
            raise Refused('invalid_request', f'{prefix or "parameters "}requires exactly one of {choices}',
                          field=prefix.rstrip('.') or None)
    for name, others in spec.get('excludes', {}).items():
        for other in others:
            if (values.get(name, properties[name]['default']) != properties[name]['default']
                    and values.get(other, properties[other]['default']) != properties[other]['default']):
                raise Refused('invalid_request', f'{prefix}{name} cannot be combined with {prefix}{other}',
                              field=f'{prefix}{other}')


def _navigate_goal(values):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x, pose.pose.position.y = float(values['x']), float(values['y'])
    yaw = values.get('yaw', 0.0)
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return NavigateToPose.Goal(pose=pose)


def _explore_goal(values):
    goal = Explore.Goal(revisit_known=values.get('revisit_known', False),
                        max_duration_sec=float(values.get('max_duration_sec', 0.0)),
                        max_radius_m=float(values.get('max_radius_m', 0.0)),
                        resume_task_id=values.get('resume_task_id', ''))
    region = values.get('region')
    if region:
        goal.region_x, goal.region_y, goal.region_radius_m = (float(region[name]) for name in ('x', 'y', 'radius_m'))
    return goal


def _search_goal(values):
    region = values.get('region', {'x': 0.0, 'y': 0.0, 'radius_m': 0.0})
    recognizers = values.get('recognizers', [])
    return Search.Goal(query=values['query'], region_x=float(region['x']), region_y=float(region['y']),
                       region_radius_m=float(region['radius_m']),
                       max_duration_sec=float(values.get('max_duration_sec', 0.0)),
                       max_travel_m=float(values.get('max_travel_m', 0.0)),
                       target_coverage=float(values.get('target_coverage', 0.0)),
                       minimum_score=float(values.get('minimum_score', 0.0)),
                       minimum_blue_fraction=float(values.get('minimum_blue_fraction', 0.0)),
                       deadline_unix_sec=float(values.get('deadline_unix_sec', 0.0)),
                       map_id=values.get('map_id', ''), map_epoch=values.get('map_epoch', ''),
                       camera_id=values.get('camera_id', ''), camera_sha256=values.get('camera_sha256', ''),
                       model_sha256s=[pair[0] for pair in recognizers],
                       proposal_revisions=[pair[1] for pair in recognizers])


def _skill_goal(values):
    return RunSkill.Goal(skill_id=values['skill_id'], version=values['version'], artifact_sha256=values['artifact_sha256'],
                         parameters_json=json.dumps(values.get('parameters', {}), sort_keys=True, allow_nan=False))


def _joint_goal(group, joints):
    """MoveIt plans from the current state to these joints, checks the current scene and executes."""
    goal = MoveGroup.Goal()
    goal.request.group_name = group
    goal.request.num_planning_attempts, goal.request.allowed_planning_time = 3, 5.0
    # The driver rejects any trajectory point whose acceleration exceeds the joint limits. At full
    # scaling the plan sits exactly on the 3.0 rad/s^2 limit and floating-point overshoot is refused,
    # so plan at the 0.1 scaling of the qualified HOME cycle.
    goal.request.max_velocity_scaling_factor = 0.1
    goal.request.max_acceleration_scaling_factor = 0.1
    goal.request.start_state.is_diff = True
    goal.request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=float(position), tolerance_above=0.01, tolerance_below=0.01,
                        weight=1.0) for name, position in joints.items()])]
    goal.planning_options.plan_only = False
    return goal


def _reach_goal(values):
    # A joint target, normally a /robot/motion/solve solution, or one of the SRDF's named arm states.
    joints = values['joints'] if 'joints' in values else ARM_STATES[values['named']]
    return _joint_goal(GROUP, {name: joints[name] for name in REACH_JOINTS})


def _gripper_goal(values):
    return _joint_goal(GRIPPER_GROUP, {GRIPPER_JOINT: values['position_rad'] if 'position_rad' in values
                                       else GRIPPER_STATES[values['state']]})


def reach_result(result):
    """A MoveGroup result without its trajectories; success is MoveIt's own error code."""
    code = (result.get('error_code') or {}).get('val')
    points = ((result.get('executed_trajectory') or {}).get('joint_trajectory') or {}).get('points') or []
    names = ((result.get('executed_trajectory') or {}).get('joint_trajectory') or {}).get('joint_names') or []
    final = dict(zip(names, points[-1]['positions'])) if points else None
    return {'moveit_error_code': code, 'error_code': 0 if code == MoveItErrorCodes.SUCCESS else (code or -1),
            'planning_time_sec': result.get('planning_time'), 'final_joints': final}


def measured_final_joints(measured, joints, now=None):
    """The measured positions of `joints` from a fresh `/joint_states` sample, or None."""
    if measured is None:
        return None
    received, positions = measured
    if (time.monotonic() if now is None else now) - received > MEASURED_JOINT_MAX_AGE_SEC:
        return None
    found = {joint: positions[joint] for joint in joints if joint in positions}
    return found if len(found) == len(joints) else None


def check_arm_jog(gateway, values):
    joint, target, duration = values['joint'], values['position_rad'], values['duration_sec']
    measured = measured_final_joints(gateway._measured, (joint,))
    if measured is None:
        raise Refused('precondition_failed', 'an arm jog requires fresh measured joints')
    lower, upper = JOINT_LIMITS[joint]
    if joint == GRIPPER_JOINT:
        lower, upper = gateway._gripper_limits
    if not lower <= target <= upper or abs(target - measured[joint]) > min(0.1, 0.2 * duration) + 1e-9:
        raise Refused('precondition_failed', 'arm jog exceeds the measured step, velocity or joint limit')


def _jog_goal(values):
    sec, nanosec = divmod(round(values['duration_sec'] * 1e9), 10**9)
    return FollowJointTrajectory.Goal(trajectory=JointTrajectory(
        joint_names=[values['joint']],
        points=[JointTrajectoryPoint(positions=[float(values['position_rad'])],
                                    time_from_start=Duration(sec=sec, nanosec=nanosec))],
    ))


def _jog_result(result):
    return {**result, 'arm_stopped': type(result.get('error_code')) is int
            and result['error_code'] != STOP_UNCONFIRMED}


def skill_result(result):
    """Decode each stop proof independently. A missing or invalid proof leaves motion uncertain."""
    try:
        report = json.loads(result['result_json'])
    except (ValueError, RecursionError):
        report = None
    return {**result, **skill_stop_proofs(report)}


def _navigate_effective(gateway, values):
    if gateway._base_authority == 'rmf':
        waypoint = values['waypoint'] if 'waypoint' in values else name_for_pose(
            gateway._waypoints, values['x'], values['y'])
        return {'waypoint': waypoint, 'max_duration_sec': gateway._timeout}
    if 'waypoint' in values:
        pose = gateway._waypoints.get(values['waypoint'])
        if pose is None:
            raise Refused('precondition_failed', f'unknown waypoint {values["waypoint"]}', field='waypoint')
        return {'x': pose[0], 'y': pose[1], 'yaw': 0.0, 'max_duration_sec': gateway._timeout}
    if 'place' in values:
        region = gateway._place(values['place'], values['map_id'], values['map_epoch'])
        pose = {'x': region['x'], 'y': region['y'], 'yaw': values.get('yaw', 0.0)}
    elif 'target' in values:
        pose = gateway.resolve_target(values['target'])
    else:
        pose = {'x': values['x'], 'y': values['y'], 'yaw': values.get('yaw', 0.0)}
    return {**{name: value for name, value in values.items() if name != 'target'}, **pose,
            'max_duration_sec': gateway._timeout}


def _explore_effective(gateway, values):
    limits, region = gateway._exploration_defaults, values.get('region')
    # A region is a place in the map: it means nothing before the robot has a pose in one.
    robot = gateway.map_position('region', '; explore without a region first') if region else None
    if values.get('resume_task_id'):
        return None
    duration, radius = task_limits(values.get('max_duration_sec', 0.0), values.get('max_radius_m', 0.0),
                                   limits['max_duration_sec'], limits['max_radius_m'])
    if region and not region_in_reach(((region['x'], region['y']), region['radius_m']), robot, radius,
                                      gateway._region_margin):
        raise Refused('precondition_failed', f'the region lies outside the {radius} m motion bound around the robot',
                      retryable=True, next_condition='move_closer', field='region')
    return {'max_duration_sec': duration, 'max_radius_m': radius, 'revisit_known': values.get('revisit_known', False),
            'resume_task_id': '', **({'region': region} if region else {})}


def _explore_bounds(gateway):
    limits = gateway._exploration_defaults or {}
    bounds = {name: {'max': value} for name, value in limits.items()}
    if 'max_radius_m' in limits:
        radius = {**_REGION['properties']['radius_m'], 'max': limits['max_radius_m']}
        bounds['region'] = {'properties': {**_REGION['properties'], 'radius_m': radius}}
    return bounds


def _check_search(gateway, values):
    if 'camera_id' in values:
        try:
            binding = camera_bindings([values['camera_id']])[values['camera_id']]
        except (ValueError, KeyError, OSError) as error:
            raise Refused('precondition_failed', 'search camera is not configured') from error
        if binding['mount'] != 'base' or binding['sha256'] != values['camera_sha256']:
            raise Refused('precondition_failed', 'moving search requires the exact base-fixed camera binding')
    if 'map_id' in values and (
            'region' not in values or (values['map_id'], values['map_epoch']) != (
                gateway._map_context.get('map_id'), gateway._map_context.get('epoch'))):
        raise Refused('precondition_failed', 'the search region belongs to another map context')


def _search_effective(gateway, values):
    defaults = gateway._search_defaults
    return {**values, **{name: values.get(name, 0.0) or defaults[name] for name in (*SEARCH_LIMITS, 'target_coverage')}}


def search_result(result):
    """The native result, with the cause its report states beside the outcome."""
    try:
        report = json.loads(result['report_json'])
    except (ValueError, RecursionError):
        report = None
    cause = report.get('cause') if isinstance(report, dict) else None
    return {**result, 'cause': cause} if isinstance(cause, str) else result


def _search_effect(state, result):
    if result.get('found') and result.get('evidence_ids'):
        return {'kind': 'label_detected', 'evidence_ids': result['evidence_ids']}
    return None


def _skill_advertisement(gateway):
    return {'effective_defaults': {'parameters': {}},
            'skills': gateway._skills,
            # The implementation kinds the runner executes, so a client acquires only runnable skills.
            'implementation_kinds': list(KINDS),
            'effects': {'per_skill': True, 'undeclared': UNDECLARED_EFFECTS}}


_NUMBER, _METRES = {'type': 'number'}, {'type': 'number', 'unit': 'm'}
_POSE = {'x': {**_METRES, 'required': True}, 'y': {**_METRES, 'required': True},
         'yaw': {'type': 'number', 'unit': 'rad', 'default': 0.0}}
_REFERENCE = {'type': 'string', 'min_length': 1, 'max_length': 128, 'required': True}
_BUDGET = {'type': 'number', 'min': 0, 'default': 0.0}
_STANDOFF = {**_METRES, 'min': MIN_STANDOFF_M, 'max': MAX_STANDOFF_M, 'default': DEFAULT_STANDOFF_M}
# A map-frame disk.
_REGION = {'type': 'object', 'unit': 'm', 'default': None, 'properties': {
    'x': _POSE['x'], 'y': _POSE['y'], 'radius_m': {**_METRES, 'exclusive_min': 0, 'required': True}}}
# One descriptor per capability. Request validation, the capability manifest and execution all
# read it, so what is advertised is what is enforced:
#   action       the ROS action that executes it; `feedback` names the field telling what a goal is doing
#   switch       the gateway parameter that enables it in this deployment, and its default
#   schema       `properties` {type, unit, min, max, exclusive_min, default, required, enum, ...},
#                `alternatives` (exactly one group of fields) and `excludes` (fields refused together)
#   bounds       tracked limits of this deployment, layered over `schema` at admission and in the manifest
#   goal         the action goal for validated parameters
#   check        refusals that need the gateway's state, before anything is held
#   effective    the parameters that will run, resolved once the resources are free; they are dispatched
#   effects      reversibility and the compensation an owner may plan; None when a skill declares its own
#   reasons      reason codes of its executor, beside the terminal ones every capability shares: the
#                `cause` its result states, else its `outcome`
#   result       what is kept of the native result; `stop_fields` the required motion stop proofs
#   effect       the evidence of an effect a finished task carries, if any
#   advertise    manifest keys beyond the derived ones: effective defaults and what a client may name
# Adding a capability is one entry here plus its resources in task_journal.CAPABILITY_RESOURCES.
CAPABILITIES = {
    'navigate': {
        'action': ('/navigate_to_pose', NavigateToPose), 'switch': ('allow_navigation', True), 'frame': 'map',
        'schema': {
            'properties': {
                'x': _METRES, 'y': _METRES, 'yaw': _POSE['yaw'],
                'place': {'type': 'string', 'min_length': 1, 'max_length': 64},
                'map_id': {'type': 'string', 'pattern': '[0-9a-f]{64}'},
                'map_epoch': {'type': 'string', 'pattern': '[0-9a-f]{32}'},
                'waypoint': {'type': 'string', 'pattern': '[A-Za-z0-9][A-Za-z0-9._-]{0,63}',
                             'description': 'A place in the RMF nav graph.'},
                'deadline_unix_sec': {'type': 'number', 'unit': 's', 'exclusive_min': 0, 'max_ahead_sec': 300},
                'max_travel_m': {**_METRES, 'exclusive_min': TRAVEL_STOP_RESERVE_M, 'max': 10},
                'target': {'type': 'object', 'properties': {
                    'anchored': {'type': 'object', 'properties': {
                        'map_pose': {'type': 'object', 'required': True, 'properties': _POSE},
                        'site_ref': _REFERENCE, 'map_ref': _REFERENCE, 'revision': _REFERENCE}},
                    'point': {'type': 'object', 'properties': {'x': _POSE['x'], 'y': _POSE['y']}},
                    'standoff_m': _STANDOFF,
                    'object': {'type': 'object', 'properties': {
                        'object_id': {'type': 'string', 'pattern': '[0-9a-f]{32}', 'required': True},
                        'standoff_m': _STANDOFF}}},
                    'alternatives': [{'required': ['anchored']},
                                     {'required': ['point'], 'optional': ['standoff_m']},
                                     {'required': ['object']}]}},
            'alternatives': [{'required': ['x', 'y'], 'optional': ['yaw']}, {'required': ['waypoint']},
                            {'required': ['target']}, {'required': ['place', 'map_id', 'map_epoch']}]},
        'goal': _navigate_goal, 'effective': _navigate_effective,
        'check': lambda gateway, values: gateway._check_navigation(values),
        'effects': {'reversibility': 'reversible', 'compensation': 'Navigate back to the starting pose.'},
        'effect': lambda state, result: {'kind': 'pose_reached', 'source': 'rmf' if 'rmf_task_id' in result else 'nav2'}
        if state == 'succeeded' else None,
        'reasons': ('budget_exhausted',),
        'advertise': lambda gateway: {'effective_defaults': {'yaw': 0.0, 'max_duration_sec': gateway._timeout},
                                      'targets': gateway.target_kinds()},
        'description': 'Map-frame x, y; yaw in radians. Or one target: {anchored} (a pose remembered under '
                       'an earlier map revision, reprojected into the current one), {point, standoff_m} (stand '
                       'that far from a map point, facing it) or {object: {object_id, standoff_m}} (the same '
                       f'around an entry of {OBJECTS_SERVICE}: its last observed estimate, not a verified '
                       'place). effective_parameters report the pose that runs and what it was resolved from. '
                       'Pauses preserve the active-time budget.'},
    'explore': {
        'action': ('/robot/explore', Explore), 'switch': ('allow_exploration', True), 'feedback': 'stage',
        'frame': 'map',
        'schema': {
            'properties': {
                'revisit_known': {'type': 'boolean', 'default': False},
                'max_duration_sec': {**_BUDGET, 'unit': 's'}, 'max_radius_m': {**_BUDGET, 'unit': 'm'},
                'region': _REGION,
                'resume_task_id': {'type': 'string', 'pattern': '([0-9a-f]{32})?', 'default': ''}},
            'excludes': {'resume_task_id': ['max_duration_sec', 'max_radius_m', 'region']}},
        'bounds': _explore_bounds, 'goal': _explore_goal, 'effective': _explore_effective,
        'defaults_attr': '_exploration_defaults', 'stop_fields': ('navigation_stopped',),
        'effects': {'reversibility': 'reversible',
                    'compensation': 'Map growth is data; navigate back to the starting pose.'},
        'advertise': lambda gateway: {'effective_defaults': (
            {**gateway._exploration_defaults, 'revisit_known': False, 'region': None, 'resume_task_id': ''}
            if gateway._exploration_defaults is not None else None)},
        'description': ('Omit parameters to explore unmapped space. revisit_known=true also revisits mapped space. '
                        'Omitted/zero limits use the tracked robot limits; positive limits may only reduce them. '
                        'Duration is active seconds; max_radius_m bounds all motion to that many metres around '
                        'the starting pose. region {x, y, radius_m} is a map-frame disk: only what is inside it '
                        'is mapped or revisited, and the robot reaches it through already-known free space '
                        'inside the motion bound. A region needs the robot localized in a map (refused with '
                        'needs_localization otherwise: explore without one first) and within reach of the '
                        'motion bound (move_closer). resume_task_id is a saved native exploration UUID and '
                        'preserves its original bounds and region.')},
    'search': {
        'action': ('/robot/search', Search), 'switch': ('allow_search', True), 'feedback': 'stage', 'frame': 'map',
        'schema': {'together': [['camera_id', 'camera_sha256', 'recognizers'], ['map_id', 'map_epoch']], 'properties': {
            'query': {'type': 'string', 'min_length': 1, 'max_length': 128, 'required': True},
            'deadline_unix_sec': {'type': 'number', 'unit': 's', 'exclusive_min': 0, 'max_ahead_sec': 600},
            'camera_id': {'type': 'string', 'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,127}'},
            'camera_sha256': {'type': 'string', 'pattern': '[0-9a-f]{64}'},
            'recognizers': {'type': 'recognizer_pairs', 'description': 'Exact model SHA-256 and proposal revision pairs.'},
            'map_id': {'type': 'string', 'pattern': '[0-9a-f]{64}'},
            'map_epoch': {'type': 'string', 'pattern': '[0-9a-f]{32}'},
            'region': _REGION,
            'max_duration_sec': {**_BUDGET, 'unit': 's'}, 'max_travel_m': {**_BUDGET, 'unit': 'm'},
            'target_coverage': {**_BUDGET, 'unit': 'fraction', 'max': 1},
            'minimum_score': {**_BUDGET, 'unit': 'fraction', 'max': 1},
            'minimum_blue_fraction': {**_BUDGET, 'unit': 'fraction', 'max': 1}}},
        'bounds': lambda gateway: ({name: {'max': gateway._search_defaults[name]} for name in SEARCH_LIMITS}
                                   if gateway._search_defaults else {}),
        'goal': _search_goal, 'effective': _search_effective, 'result': search_result, 'check': _check_search,
        'defaults_attr': '_search_defaults', 'stop_fields': ('navigation_stopped',),
        'effects': {'reversibility': 'reversible',
                    'compensation': 'Observations are data; navigate back to the starting pose.'},
        'effect': _search_effect,
        'reasons': ('found', 'coverage_reached', 'inaccessible', 'budget_exhausted', 'incapable', 'unmapped',
                    *INCAPABLE_CODES.values()),
        'advertise': lambda gateway: {
            'effective_defaults': (dict(gateway._search_defaults, region=None)
                                   if gateway._search_defaults is not None else None),
            'labels': '/robot/perception/profile', 'max_label_chars': query_limits()['max_label_chars'],
            'outcomes': ['found', 'coverage_reached', 'inaccessible', 'budget_exhausted', 'incapable', 'unmapped',
                         'canceled', 'failed'],
            # What `incapable` is narrowed to, as the reason code, when the vocabulary is the cause.
            'incapable_causes': sorted(INCAPABLE_CODES.values())},
        'description': ('Moves the base between viewpoints chosen by expected information gain until a detection '
                        'of the query label meets minimum_score and minimum_blue_fraction, target_coverage '
                        'of the searchable mapped region has fresh evidence '
                        'of absence, or a budget ends. query is any one label an open-vocabulary recognizer can '
                        'be asked for (letters, digits, spaces, hyphens and apostrophes, up to max_label_chars): '
                        'the search holds the perception query, the detector asks for exactly that label unless '
                        'the query in force already includes it, and the query it replaced is in force again '
                        'when the task ends, however it ends. While only a closed-vocabulary recognizer serves '
                        '(the local fallback), only labels of its catalogue can be searched: another label ends '
                        'incapable with reason closed_vocabulary and no motion. '
                        'region {x, y, radius_m} is map-frame, default the tracked motion bound. Results carry '
                        'evidence_ids, coverage_fraction and a negative-evidence report; "not found" holds only '
                        'for the covered cells. Zero/omitted limits use the tracked limits; positive limits may '
                        'only reduce them.')},
    'skill': {
        'action': ('/robot/skills/run', RunSkill), 'switch': ('allow_skills', False), 'feedback': 'stage',
        # Only the shape; admission resolves the registry entry, its pins and its declared parameters.
        'schema': {'properties': {
            'skill_id': {'type': 'string', 'pattern': SKILL_ID.pattern, 'required': True},
            'parameters': {'type': 'object', 'default': {}},
            'version': {'type': 'integer', 'min': 1, 'max': SKILL_VERSION_MAX, 'required': True},
            'artifact_sha256': {'type': 'string', 'pattern': '[0-9a-f]{64}', 'required': True}}},
        'goal': _skill_goal, 'check': lambda gateway, values: gateway._check_skill(values),
        'effects': None, 'result': skill_result, 'stop_fields': SKILL_STOP_FIELDS,
        'advertise': _skill_advertisement,
        'description': 'Run a qualified registered skill implementation on the arm and, when the skill '
                       'declares base commands, on the base; version and artifact_sha256 pin the entry '
                       'a plan was made for. Success means the implementation finished, not that the world '
                       'reached the goal; verify the effect independently. Each skill lists the resources it '
                       'commands or reads (arm, base, camera); admission holds the capability resources '
                       'whatever the skill uses.'},
    'reach': {
        'action': ('/move_action', MoveGroup), 'switch': ('allow_reach', False), 'feedback': 'state',
        'schema': {
            'properties': {
                'joints': {'type': 'object', 'unit': 'rad', 'properties': {
                    name: {'type': 'number', 'unit': 'rad', 'min': JOINT_LIMITS[name][0], 'max': JOINT_LIMITS[name][1],
                           'required': True} for name in REACH_JOINTS}},
                'deadline_unix_sec': {'type': 'number', 'unit': 's', 'exclusive_min': 0, 'max_ahead_sec': 600},
                'named': {'type': 'string', 'enum': sorted(ARM_STATES)}},
            'alternatives': [{'required': ['joints'], 'optional': ['deadline_unix_sec']}, {'required': ['named']}]},
        'goal': _reach_goal, 'result': reach_result,
        'effective': lambda _gateway, values: {'joints': ARM_STATES[values['named']]} if 'named' in values else None,
        'effects': {'reversibility': 'reversible',
                    'compensation': 'Move the arm back to its starting joint positions.'},
        'advertise': lambda _gateway: {
            'effective_defaults': {}, 'joints': list(REACH_JOINTS),
            'limits': {name: list(JOINT_LIMITS[name]) for name in REACH_JOINTS},
            'named_states': ARM_STATES, 'solver': MOTION_SERVICE},
        'description': 'Move the arm to a joint target, normally a feasible solution from '
                       f'{MOTION_SERVICE}, or to a named SRDF arm state. MoveIt plans from the current state '
                       'and checks the current scene again; success means the motion finished, not that a '
                       'constraint holds. Verify it with the solver.'},
    'gripper': {
        'action': ('/move_action', MoveGroup), 'switch': ('allow_gripper', False), 'feedback': 'state',
        'schema': {
            'properties': {
                'state': {'type': 'string', 'enum': sorted(GRIPPER_STATES)},
                'position_rad': {'type': 'number', 'unit': 'rad', 'min': JOINT_LIMITS[GRIPPER_JOINT][0],
                                 'max': JOINT_LIMITS[GRIPPER_JOINT][1]}},
            'alternatives': [{'required': ['state']}, {'required': ['position_rad']}]},
        'bounds': lambda gateway: {'position_rad': dict(zip(('min', 'max'), gateway._gripper_limits))},
        'goal': _gripper_goal, 'result': reach_result,
        'effective': lambda gateway, values: ({'position_rad': gateway._gripper_states[values['state']]}
                                              if 'state' in values else None),
        # Opening releases what the claw holds and closing may grasp: moving it back restores neither.
        'effects': {'reversibility': 'compensable',
                    'compensation': 'Move the gripper back to its starting position and verify what it holds.'},
        'advertise': lambda gateway: {'effective_defaults': {}, 'joint': GRIPPER_JOINT,
                                      'named_states': gateway._gripper_states},
        'description': 'Move the claw to a named SRDF gripper state or to position_rad within its limits, through '
                       'MoveIt and the arm controller like a reach. Success means the motion finished, not that '
                       'anything is held; verify a grasp or a release independently.'},
    'arm_jog': {
        'action': ('/arm_controller/follow_joint_trajectory', FollowJointTrajectory),
        'switch': ('allow_arm_jog', False),
        'schema': {'properties': {
            'joint': {'type': 'string', 'enum': list(ARM_JOINTS), 'required': True},
            'position_rad': {'type': 'number', 'unit': 'rad', 'required': True},
            'duration_sec': {'type': 'number', 'unit': 's', 'min': 0.3, 'max': 5, 'required': True},
        }},
        'check': check_arm_jog, 'goal': _jog_goal, 'result': _jog_result,
        'stop_fields': ('arm_stopped',),
        'effects': {'reversibility': 'reversible',
                    'compensation': 'Return the joint to its measured start position.'},
        'advertise': lambda _gateway: {'limits': {name: list(JOINT_LIMITS[name]) for name in ARM_JOINTS}},
        'description': 'Operator-only bounded move of one joint through the guarded motor controller.',
    },
    'capture': {
        # A still frame from a mounted camera: no motion, but it holds the base and
        # the perception query so a production record is never taken mid-manoeuvre.
        'native': True, 'switch': ('allow_capture', True),
        'schema': {'properties': {
            'camera': {'type': 'string', 'enum': list(CAPTURE_CAMERAS), 'default': 'front'},
            'label': {'type': 'string', 'pattern': '[A-Za-z0-9._-]{0,64}', 'default': ''},
            'max_age_sec': {'type': 'number', 'unit': 's', 'min': 0.1, 'max': 60.0, 'default': 2.0}}},
        'check': lambda gateway, values: gateway._check_capture(values),
        'effects': {'reversibility': 'reversible', 'compensation': 'Delete the artifact; no robot motion occurred.'},
        'advertise': lambda gateway: {'effective_defaults': {'camera': 'front', 'label': '', 'max_age_sec': 2.0},
                                      'directory': str(gateway._capture.directory)},
        'description': 'Save one fresh image from a mounted camera to the capture directory and return its path, '
                       'sha256 and stamp. It never moves the base or arm; a stale frame is refused, never '
                       'returned as a new observation.'},
}


def task_values(capability, text):
    """Keep untrusted commands finite, small and limited to what the capability's descriptor states."""
    if capability not in CAPABILITIES:
        raise Refused('invalid_request', 'unsupported capability', field='capability')
    if len(text.encode()) > TASK_PARAMETER_BYTES:
        raise Refused('invalid_request', f'parameters exceed {TASK_PARAMETER_BYTES} bytes')
    try:
        values = json.loads(text)
    except RecursionError as error:
        raise Refused('invalid_request', 'parameters JSON is nested too deeply') from error
    if not isinstance(values, dict):
        raise Refused('invalid_request', 'parameters must be an object')
    check_object(CAPABILITIES[capability]['schema'], values)
    return values


def task_goal(capability, values):
    """Validate the action's effective parameters and construct the native goal."""
    spec = CAPABILITIES[capability]
    check_object(spec['schema'], values)
    return spec['goal'](values)


def reason_code(capability, state, result):
    """The stable reason of a terminal native result: the executor's own cause or outcome when it declares one."""
    for code in (result.get('cause'), result.get('outcome')):
        if code in CAPABILITIES[capability].get('reasons', ()):
            return code
    if state != 'failed':
        return state
    if result.get('error_code', 0):
        return 'executor_error'
    return 'incomplete' if result.get('complete') is False else 'executor_aborted'
