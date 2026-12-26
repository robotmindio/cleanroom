"""The arm capabilities through MoveIt's MoveGroup (reach and gripper) and the motion solver's advertisement."""

import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from uuid import uuid4
import xml.etree.ElementTree as ET

from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

from lekiwi_rmf.arm_trajectory import ARM_JOINTS, JOINT_LIMITS
from lekiwi_rmf.arm_start_guard import ArmStartGuard
from lekiwi_rmf.execution_stop import CONTROLLER_ACTION
from lekiwi_rmf.motion_constraints import PLANNING_FRAME, TOOL_LINK
from lekiwi_rmf.srv import TaskApi
from lekiwi_rmf.skills import Skill
from lekiwi_rmf.task_capabilities import CAPABILITIES, REACH_JOINTS, reach_result, task_goal
from lekiwi_rmf.task_gateway import TaskGateway
from lekiwi_rmf.task_journal import Refused
from ros_test_utils import release_graph

TARGET = {'arm_shoulder_pan': 0.2, 'arm_shoulder_lift': 0.5, 'arm_elbow_flex': -0.4,
          'arm_wrist_flex': 0.3, 'arm_wrist_roll': 0.0}
CONFIG = Path(__file__).parents[1] / 'config'


def srdf_state(group, name):
    """The SRDF's own joint values, read here independently of the gateway."""
    state, = ET.parse(CONFIG / 'lekiwi.srdf').getroot().findall(f"group_state[@name='{name}'][@group='{group}']")
    return {joint.get('name'): float(joint.get('value')) for joint in state.findall('joint')}


def wait(predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError('ROS operation did not complete')


@pytest.mark.parametrize('parameters', [
    {}, {'joints': {}}, {'joints': {**TARGET, 'arm_gripper': 0.0}},
    {'joints': {k: v for k, v in TARGET.items() if k != 'arm_wrist_roll'}},
    {'joints': {**TARGET, 'arm_shoulder_pan': 3.5}}, {'joints': {**TARGET, 'arm_elbow_flex': True}},
    {'joints': TARGET, 'solution_id': 'motion-1'}, {'joints': TARGET, 'speed': 1.0},
    {'named': 'nowhere'}, {'named': 7}, {'named': 'home', 'joints': TARGET}, {'named': 'open'},
])
def test_invalid_reach_targets_are_refused(parameters):
    with pytest.raises(ValueError):
        task_goal('reach', parameters)


@pytest.mark.parametrize('parameters', [
    {}, {'state': 'ajar'}, {'state': 'home'}, {'state': 'open', 'position_rad': 0.1}, {'position_rad': True},
    {'position_rad': JOINT_LIMITS['arm_gripper'][1] + 0.01}, {'position_rad': JOINT_LIMITS['arm_gripper'][0] - 0.01},
    {'state': 'open', 'speed': 1.0}, {'joints': TARGET},
])
def test_invalid_gripper_targets_are_refused(parameters):
    with pytest.raises(ValueError):
        task_goal('gripper', parameters)


@pytest.mark.parametrize('name', ['home', 'travel_stow', 'supported_rest'])
def test_a_named_reach_is_the_srdf_arm_state(name):
    goal = task_goal('reach', {'named': name})
    assert goal.request.group_name == 'arm'
    constraints = goal.request.goal_constraints[0].joint_constraints
    assert {item.joint_name: item.position for item in constraints} == srdf_state('arm', name)
    assert set(srdf_state('arm', name)) == set(REACH_JOINTS)


@pytest.mark.parametrize('parameters,position', [
    ({'state': 'open'}, srdf_state('gripper', 'open')['arm_gripper']),
    ({'state': 'closed'}, srdf_state('gripper', 'closed')['arm_gripper']),
    ({'state': 'travel_stow'}, srdf_state('gripper', 'travel_stow')['arm_gripper']), ({'position_rad': 0.4}, 0.4)])
def test_a_gripper_goal_moves_only_the_claw_through_the_same_moveit_request(parameters, position):
    goal = task_goal('gripper', parameters)
    reach = task_goal('reach', {'joints': TARGET})
    assert goal.request.group_name == 'gripper' and not goal.planning_options.plan_only
    constraint, = goal.request.goal_constraints[0].joint_constraints
    assert (constraint.joint_name, constraint.position) == ('arm_gripper', position)
    assert (constraint.tolerance_above, constraint.tolerance_below) == (0.01, 0.01)
    assert (goal.request.num_planning_attempts, goal.request.allowed_planning_time, goal.request.start_state.is_diff) == (
        reach.request.num_planning_attempts, reach.request.allowed_planning_time, reach.request.start_state.is_diff)


def test_reach_goal_asks_moveit_to_plan_and_execute_to_the_joint_target():
    goal = task_goal('reach', {'joints': TARGET})
    request = goal.request
    assert request.group_name == 'arm' and request.start_state.is_diff and not goal.planning_options.plan_only
    constraints = request.goal_constraints[0].joint_constraints
    assert {item.joint_name: item.position for item in constraints} == pytest.approx(TARGET)
    assert all(item.tolerance_above == item.tolerance_below == 0.01 for item in constraints)


def test_reach_result_keeps_only_moveits_outcome_and_final_joints():
    success = reach_result({'error_code': {'val': MoveItErrorCodes.SUCCESS}, 'planning_time': 0.2,
                            'executed_trajectory': {'joint_trajectory': {
                                'joint_names': list(REACH_JOINTS),
                                'points': [{'positions': [0.0] * 5}, {'positions': list(TARGET.values())}]}}})
    assert success == {'moveit_error_code': 1, 'error_code': 0, 'planning_time_sec': 0.2, 'final_joints': TARGET}
    failure = reach_result({'error_code': {'val': MoveItErrorCodes.PLANNING_FAILED}})
    assert failure['error_code'] == MoveItErrorCodes.PLANNING_FAILED and failure['final_joints'] is None


class FakeMoveGroup(Node):
    def __init__(self, context, arm_store):
        super().__init__('fake_move_group', context=context)
        self.arm = ArmStartGuard(self, path=arm_store)
        self.jogging = threading.Event()
        self.jog_requests = []
        self.code = MoveItErrorCodes.SUCCESS
        self.hold = False
        self.fill = True  # whether the result carries an executed trajectory
        self.goals = []
        self.server = ActionServer(self, MoveGroup, '/move_action', self.execute,
                                   goal_callback=lambda _: GoalResponse.ACCEPT,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())
        self.controller = ActionServer(self, FollowJointTrajectory, CONTROLLER_ACTION, self.jog,
                                       callback_group=ReentrantCallbackGroup())

    def destroy_node(self):
        self.server.destroy()
        self.controller.destroy()
        self.arm.close()
        return super().destroy_node()

    def execute(self, goal):
        self.goals.append(goal.request)
        result = MoveGroup.Result()
        result.error_code.val = self.code
        constraints = goal.request.request.goal_constraints[0].joint_constraints
        if self.fill:
            result.executed_trajectory.joint_trajectory.joint_names = list(REACH_JOINTS)
            point = JointTrajectoryPoint(positions=[item.position for item in constraints])
            result.executed_trajectory.joint_trajectory.points = [point]
        child = None
        if result.error_code.val != MoveItErrorCodes.PLANNING_FAILED:
            child = SimpleNamespace(goal_id=SimpleNamespace(uuid=uuid4().bytes),
                                    request=FollowJointTrajectory.Goal(trajectory=JointTrajectory(
                                        joint_names=[item.joint_name for item in constraints],
                                        points=[JointTrajectoryPoint(positions=[item.position for item in constraints])])))
            self.arm.begin(child)
            self.arm.authorize_start(child)
        while self.hold:
            goal.publish_feedback(MoveGroup.Feedback(state='MONITOR'))
            time.sleep(0.05)
        if child is not None and result.error_code.val == MoveItErrorCodes.SUCCESS:
            self.arm.finish(child)
        goal.succeed()
        return result

    def jog(self, goal):
        self.arm.begin(goal)
        self.arm.authorize_start(goal)
        self.jog_requests.append(goal.request)
        self.jogging.set()
        while self.hold:
            time.sleep(0.02)
        self.arm.finish(goal)
        goal.succeed()
        return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.SUCCESSFUL)


@pytest.fixture
def reach(tmp_path):
    context = Context()
    rclpy.init(context=context)
    fake = FakeMoveGroup(context, tmp_path / 'arm-scopes.db')
    gateway = TaskGateway(context=context, parameter_overrides=[
        Parameter('database_path', value=str(tmp_path / 'tasks.sqlite3')), Parameter('allow_reach', value=True),
        Parameter('allow_gripper', value=True), Parameter('allow_arm_jog', value=True)])
    solver = Node('fake_motion_solver', context=context)
    solver.create_service(TaskApi, '/robot/motion/solve', lambda _request, response: response)
    client = Node('reach_client', context=context)
    fake.gateway = gateway  # lets a test reach the gateway's measured-state cache
    executor = MultiThreadedExecutor(num_threads=6, context=context)
    for node in (fake, gateway, solver, client):
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    services = {name: client.create_client(TaskApi, f'/robot/tasks/v2/{name}') for name in ('submit', 'status')}
    capabilities = client.create_client(Trigger, '/robot/capabilities')

    def call(service, request):
        future = service.call_async(request)
        wait(future.done)
        return future.result()

    def api(name, values):
        reply = call(services[name], TaskApi.Request(schema=2, request_json=json.dumps(values)))
        return reply.ok, reply.error, json.loads(reply.response_json or 'null')

    def catalog():
        return json.loads(call(capabilities, Trigger.Request()).message)

    wait(lambda: all(item.service_is_ready() for item in services.values())
         and gateway._action_clients['reach'].server_is_ready()
         and gateway._action_clients['arm_jog'].server_is_ready())
    try:
        yield fake, api, catalog
    finally:
        release_graph(executor=executor, thread=thread, nodes=(client, solver, gateway, fake), context=context)


def test_reach_and_the_motion_solver_are_advertised(reach):
    _, _, catalog = reach
    document = catalog()
    entry = next(item for item in document['capabilities'] if item['name'] == 'reach')
    assert entry['available'] and entry['resources'] == ['arm', 'base'] and entry['units'] == {'joints': 'rad', 'deadline_unix_sec': 's'}
    assert entry['effects']['reversibility'] == 'reversible'
    assert document['task_api']['schemas'] == [2]
    assert entry['joints'] == list(REACH_JOINTS) and entry['solver'] == '/robot/motion/solve'
    wait(lambda: catalog()['motion']['available'])
    motion = catalog()['motion']
    assert motion['operations'] == ['solve', 'verify'] and motion['execute'] == 'reach'
    assert motion['schema'] == 1
    assert (motion['planning_frame'], motion['tool_link']) == (PLANNING_FRAME, TOOL_LINK)
    assert entry['parameters'] == ['joints', 'deadline_unix_sec', 'named'] and entry['required_parameters'] == []
    assert entry['schema']['alternatives'] == [
        {'required': ['joints'], 'optional': ['deadline_unix_sec']}, {'required': ['named']}]


@pytest.mark.parametrize('code,state', [(MoveItErrorCodes.SUCCESS, 'succeeded'),
                                        (MoveItErrorCodes.PLANNING_FAILED, 'failed'),
                                        (MoveItErrorCodes.CONTROL_FAILED, 'unknown')])
def test_reach_terminal_state_is_moveits_error_code(reach, code, state):
    fake, api, _ = reach
    fake.code = code
    ok, error, view = api('submit', {'task_id': f'reach-{code}', 'capability': 'reach', 'owner': 'planner',
                                     'parameters': {'joints': TARGET}})
    assert ok, (error, view)
    assert view['admitted'] and view['task']['resources'] == ['arm', 'base']

    def terminal():
        return api('status', {'task_id': f'reach-{code}'})[2]['task']['state'] == state
    wait(terminal)
    view = api('status', {'task_id': f'reach-{code}'})[2]['task']
    assert view['state'] == state
    if state == 'unknown':
        assert view['holding_resources'] and view['reason_code'] == 'arm_stop_unconfirmed'
    assert len(fake.goals) == 1


def test_a_running_reach_reports_moveits_own_state(reach):
    fake, api, _ = reach
    fake.hold = True
    try:
        assert api('submit', {'task_id': 'reach-held', 'capability': 'reach', 'owner': 'planner',
                              'parameters': {'joints': TARGET}})[0]
        wait(lambda: api('status', {'task_id': 'reach-held'})[2]['task']['detail'] == 'MONITOR')
        assert api('status', {'task_id': 'reach-held'})[2]['task']['state'] == 'running'
    finally:
        fake.hold = False
    wait(lambda: api('status', {'task_id': 'reach-held'})[2]['task']['state'] == 'succeeded')


def test_a_jog_binds_the_controller_to_its_exact_action_uuid(reach):
    fake, api, _ = reach
    joint = 'arm_shoulder_pan'
    publisher = fake.create_publisher(JointState, '/joint_states', 10)
    fake.hold = True
    try:
        def measured():
            publisher.publish(JointState(name=[joint], position=[0.0]))
            return fake.gateway._measured is not None

        wait(measured)
        ok, error, view = api('submit', {'task_id': 'jog', 'capability': 'arm_jog', 'owner': 'operator/arm-jog',
                                         'parameters': {'joint': joint, 'position_rad': 0.04, 'duration_sec': 0.5}})
        assert ok, (error, view)
        wait(fake.jogging.is_set)
        request, = fake.jog_requests
        unrelated = SimpleNamespace(goal_id=SimpleNamespace(uuid=uuid4().bytes), request=request)
        with pytest.raises(ValueError, match='does not own the jog reservation'):
            fake.arm.begin(unrelated)
    finally:
        fake.hold = False
    wait(lambda: api('status', {'task_id': 'jog'})[2]['task']['state'] == 'succeeded')
    task = api('status', {'task_id': 'jog'})[2]['task']
    assert task['result']['arm_scope_id'] and task['result']['arm_stopped'] and not task['holding_resources']


def test_a_named_reach_runs_as_the_joints_it_names(reach):
    fake, api, catalog = reach
    entry = next(item for item in catalog()['capabilities'] if item['name'] == 'reach')
    assert entry['named_states']['travel_stow'] == srdf_state('arm', 'travel_stow')
    assert entry['schema']['properties']['named']['enum'] == ['home', 'supported_rest', 'travel_stow']
    ok, error, view = api('submit', {'task_id': 'stow', 'capability': 'reach', 'owner': 'planner',
                                     'parameters': {'named': 'travel_stow'}})
    assert ok, (error, view)
    assert view['task']['parameters'] == {'named': 'travel_stow'}
    assert view['task']['effective_parameters'] == {'joints': srdf_state('arm', 'travel_stow')}
    wait(lambda: api('status', {'task_id': 'stow'})[2]['task']['state'] == 'succeeded')
    request, = fake.goals
    assert request.request.group_name == 'arm'
    assert {item.joint_name: item.position for item in
            request.request.goal_constraints[0].joint_constraints} == srdf_state('arm', 'travel_stow')


def test_the_gripper_is_advertised_and_holds_the_arm_like_a_reach(reach):
    fake, api, catalog = reach
    entry = next(item for item in catalog()['capabilities'] if item['name'] == 'gripper')
    assert entry['available'] and entry['resources'] == ['arm', 'base'] and entry['units'] == {'position_rad': 'rad'}
    assert entry['parameters'] == ['state', 'position_rad'] and entry['required_parameters'] == []
    assert entry['schema']['alternatives'] == [{'required': ['state']}, {'required': ['position_rad']}]
    # Opening releases and closing grasps. Moving back requires a separate compensating task.
    assert entry['effects']['reversibility'] == 'compensable'
    assert entry['named_states'] == {name: srdf_state('gripper', name)['arm_gripper']
                                     for name in ('open', 'closed', 'travel_stow')}
    properties = entry['schema']['properties']
    assert properties['state'] == {'type': 'string', 'enum': ['closed', 'open', 'travel_stow']}
    assert (properties['position_rad']['min'], properties['position_rad']['max']) == JOINT_LIMITS['arm_gripper']
    assert entry['schema']['preconditions'][1] == {
        'condition': 'action_server_ready', 'action': '/move_action', 'satisfied': True}
    fake.hold = True
    try:
        assert api('submit', {'task_id': 'reach', 'capability': 'reach', 'owner': 'planner',
                              'parameters': {'joints': TARGET}})[0]
        # One arm: the claw waits for the reach, and the reach for the claw.
        ok, error, data = api('submit', {'task_id': 'grip', 'capability': 'gripper', 'owner': 'planner',
                                         'parameters': {'state': 'closed'}})
        assert (ok, error) == (False, 'resource_busy') and data['next_condition'] == 'wait_resource_free'
        assert {holder['resource'] for holder in data['holders']} == {'arm', 'base'}
    finally:
        fake.hold = False
    wait(lambda: api('status', {'task_id': 'reach'})[2]['task']['state'] == 'succeeded')
    ok, error, view = api('submit', {'task_id': 'grip', 'capability': 'gripper', 'owner': 'planner',
                                     'parameters': {'state': 'closed'}, 'resources': ['arm', 'base']})
    assert ok, (error, view)
    assert view['task']['resources'] == ['arm', 'base']
    assert view['task']['effective_parameters'] == {'position_rad': srdf_state('gripper', 'closed')['arm_gripper']}
    wait(lambda: api('status', {'task_id': 'grip'})[2]['task']['state'] == 'succeeded')
    task = api('status', {'task_id': 'grip'})[2]['task']
    assert task['reason_code'] == 'succeeded' and task['result']['moveit_error_code'] == MoveItErrorCodes.SUCCESS
    request = fake.goals[-1].request
    constraint, = request.goal_constraints[0].joint_constraints
    assert request.group_name == 'gripper' and len(fake.goals) == 2
    assert (constraint.joint_name, constraint.position) == ('arm_gripper', srdf_state('gripper', 'closed')['arm_gripper'])


def test_a_failed_gripper_motion_is_moveits_error_and_asks_for_compensation(reach):
    fake, api, _ = reach
    fake.code = MoveItErrorCodes.PLANNING_FAILED
    assert api('submit', {'task_id': 'grip', 'capability': 'gripper', 'owner': 'planner',
                          'parameters': {'position_rad': 0.4}})[0]
    wait(lambda: api('status', {'task_id': 'grip'})[2]['task']['state'] == 'failed')
    task = api('status', {'task_id': 'grip'})[2]['task']
    assert task['reason_code'] == 'executor_error' and task['compensation_required']
    assert task['result']['moveit_error_code'] == MoveItErrorCodes.PLANNING_FAILED


def test_the_arm_capabilities_follow_the_tracked_deployment_switch(tmp_path):
    tracked = yaml.safe_load((CONFIG / 'robot_tasks.yaml').read_text())['robot_tasks']['ros__parameters']
    # The tracked deployment opts into the three arm capability switches.
    assert all(tracked[name] is True for name in ('allow_skills', 'allow_reach', 'allow_gripper'))
    context = Context()
    rclpy.init(context=context)
    # The arm capabilities default to disabled without the deployment file.
    gateway = TaskGateway(context=context, parameter_overrides=[
        Parameter('database_path', value=str(tmp_path / 'tasks.sqlite3'))])
    try:
        reply = gateway._capabilities(None, Trigger.Response())
        document = json.loads(reply.message)
        for name in ('reach', 'gripper', 'skill'):
            entry = next(item for item in document['capabilities'] if item['name'] == name)
            assert not entry['available'] and not entry['schema']['preconditions'][0]['satisfied']
            with pytest.raises(Refused) as refusal:
                parameters = {'reach': {'named': 'home'}, 'gripper': {'state': 'open'},
                              'skill': {'skill_id': 'any', 'version': 1, 'artifact_sha256': 'a' * 64}}[name]
                gateway._admit({'task_id': 'probe', 'capability': name, 'parameters': parameters, 'owner': 'planner'})
            assert refusal.value.code == 'capability_unavailable'
            assert refusal.value.data == {'retryable': False, 'next_condition': 'enable_capability'}
        assert document['motion']['available'] is False
    finally:
        gateway.destroy_node()
        context.try_shutdown()


def test_the_gripper_uses_the_calibrated_range_moveit_plans_with(tmp_path):
    calibration = tmp_path / 'calibration.json'
    calibration.write_text(json.dumps({'zero_positions': {**dict.fromkeys(ARM_JOINTS, 0.0), 'arm_gripper': 0.1},
                                       'directions': dict.fromkeys(ARM_JOINTS, 1.0)}))
    lower, upper = JOINT_LIMITS['arm_gripper']
    context = Context()
    rclpy.init(context=context)
    gateway = TaskGateway(context=context, parameter_overrides=[
        Parameter('database_path', value=str(tmp_path / 'tasks.sqlite3')),
        Parameter('arm_calibration_file', value=str(calibration))])
    try:
        document = json.loads(gateway._capabilities(None, Trigger.Response()).message)
        entry = next(item for item in document['capabilities'] if item['name'] == 'gripper')
        # Zero is jaw contact; the raw servo range past it and past the calibrated opening is not reachable.
        assert entry['named_states'] == {'closed': 0.0, 'open': pytest.approx(upper - 0.1),
                                         'travel_stow': srdf_state('gripper', 'travel_stow')['arm_gripper']}
        position = entry['schema']['properties']['position_rad']
        assert (position['min'], position['max']) == (lower, pytest.approx(upper - 0.1))
        assert gateway._schema('gripper')['properties']['position_rad'] == position
        with pytest.raises(Refused) as refusal:
            gateway._admit({'task_id': 'probe', 'capability': 'gripper', 'parameters': {'position_rad': upper},
                            'owner': 'planner'})
        assert refusal.value.code == 'invalid_request' and refusal.value.data['field'] == 'position_rad'
        effective = CAPABILITIES['gripper']['effective']
        assert effective(gateway, {'state': 'closed'}) == {'position_rad': 0.0}
        assert effective(gateway, {'state': 'open'}) == {'position_rad': pytest.approx(upper - 0.1)}
    finally:
        gateway.destroy_node()
        context.try_shutdown()


def test_a_finished_reach_reports_the_measured_pose_when_moveit_returns_none(reach):
    fake, api, _ = reach
    # The simple controller manager returns an empty executed_trajectory, so the gateway falls
    # back to the newest measured joints rather than claiming it does not know where the arm is.
    fake.fill = False
    publisher = fake.create_publisher(JointState, '/joint_states', 10)
    stop = threading.Event()

    def publish():
        message = JointState()
        message.name = list(ARM_JOINTS)
        message.position = [TARGET.get(name, 0.0) for name in ARM_JOINTS]
        while not stop.is_set():
            publisher.publish(message)
            time.sleep(0.05)

    thread = threading.Thread(target=publish, daemon=True)
    thread.start()
    try:
        # The fallback only applies to a sample the gateway actually holds.
        wait(lambda: fake.gateway._measured is not None)
        ok, error, view = api('submit', {'task_id': 'measured', 'capability': 'reach', 'owner': 'planner',
                                         'parameters': {'joints': TARGET}})
        assert ok, (error, view)
        wait(lambda: api('status', {'task_id': 'measured'})[2]['task']['state'] == 'succeeded')
        result = api('status', {'task_id': 'measured'})[2]['task']['result']
    finally:
        stop.set()
        thread.join()
    assert result['final_joints'] == TARGET
    assert result['final_joints_source'] == 'joint_states'


def test_the_skill_capability_is_unavailable_until_a_qualified_skill_is_registered(tmp_path):
    context = Context()
    rclpy.init(context=context)
    gateway = TaskGateway(context=context, parameter_overrides=[
        Parameter('database_path', value=str(tmp_path / 'tasks.sqlite3')),
        Parameter('allow_skills', value=True)])
    try:
        def registry_state():
            document = json.loads(gateway._capabilities(None, Trigger.Response()).message)
            entry = next(item for item in document['capabilities'] if item['name'] == 'skill')
            return entry, {item['condition']: item['satisfied'] for item in entry['schema']['preconditions']}

        entry, conditions = registry_state()
        assert conditions['skill_registry'] is False and not entry['available']
        gateway._registry = {'wave': Skill(
            'wave', 1, 'wave the claw', 'qualified', 'lerobot_policy', tmp_path / 'checkpoint', 'a' * 64,
            ARM_JOINTS, (), 10, 5.0, 0.1, {}, {'reversibility': 'reversible', 'compensation': 'lower it'}, 'wave')}
        entry, conditions = registry_state()
        assert conditions['skill_registry'] is True
    finally:
        gateway.destroy_node()
        context.try_shutdown()
