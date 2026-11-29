"""Arm rest recovery: which settled pose triggers it, what it asks MoveIt for, and one attempt.

The MoveIt services are fakes here; the pose windows and the request are the contract. The
real plan and execution are exercised on the robot.
"""

import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetMotionPlan
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectoryPoint

from lekiwi_rmf.arm_rest_recovery import GROUP_JOINTS, REST_REGION, ArmRestRecovery, arm_rest, stow_request
from lekiwi_rmf.arm_trajectory import ARM_JOINTS
from ros_test_utils import release_graph

CONFIG = Path(__file__).parents[1] / 'config'


def srdf_state(group, name):
    state, = ET.parse(CONFIG / 'lekiwi.srdf').getroot().findall(f"group_state[@name='{name}'][@group='{group}']")
    return {joint.get('name'): float(joint.get('value')) for joint in state.findall('joint')}


STOW = srdf_state('arm', 'travel_stow')
# The operator-repositioned fold, one of the settles measured on the robot.
SETTLED = {'arm_shoulder_pan': 0.9, 'arm_shoulder_lift': -0.9651095380258754,
           'arm_elbow_flex': 1.5727142710278574, 'arm_wrist_flex': 0.4955967897970711,
           'arm_wrist_roll': -0.016877909250054834}


def wait(predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def test_a_folded_arm_rests_on_the_support_at_any_pan_and_any_wrist():
    # The pads are on the forearm, so pan and the whole wrist group cannot move the
    # contact: every one of these is a place the arm can come to rest.
    for pan in (-1.9, 0.0, 1.9):
        for flex in (0.0, 0.6, 1.2, 1.6):
            for roll in (-1.0, 0.0, 1.0):
                assert arm_rest({**SETTLED, 'arm_shoulder_pan': pan,
                                 'arm_wrist_flex': flex, 'arm_wrist_roll': roll}) is not None


def test_the_region_edges_are_inclusive_and_a_lifted_or_unfolded_arm_is_not_a_rest():
    for name, (low, high) in REST_REGION.items():
        assert arm_rest({**SETTLED, name: low}) is not None
        assert arm_rest({**SETTLED, name: high}) is not None
    assert arm_rest({**SETTLED, 'arm_shoulder_lift': -0.5}) is None
    assert arm_rest({**SETTLED, 'arm_elbow_flex': 0.6}) is None
    assert arm_rest({**STOW, 'arm_shoulder_lift': STOW['arm_shoulder_lift'] + 1.0}) is None
    assert arm_rest({'arm_shoulder_lift': -1.5}) is None
    assert arm_rest({**SETTLED, 'arm_shoulder_lift': float('nan')}) is None


def test_stow_request_plans_from_the_settled_arm_to_the_srdf_travel_stow():
    request = stow_request(SETTLED).motion_plan_request
    assert request.group_name == 'arm'
    assert (request.max_velocity_scaling_factor, request.max_acceleration_scaling_factor) == (0.1, 0.1)
    assert request.start_state.joint_state.name == list(GROUP_JOINTS)
    assert dict(zip(request.start_state.joint_state.name, request.start_state.joint_state.position)) == pytest.approx(
        {name: SETTLED[name] for name in GROUP_JOINTS})
    constraint, *rest = request.goal_constraints[0].joint_constraints
    assert {item.joint_name: item.position for item in [constraint, *rest]} == pytest.approx(STOW)


class FakeRobot(Node):
    """The planning service, the execution action and the safety inputs the node consumes."""

    def __init__(self, context):
        super().__init__('fake_arm_robot', context=context)
        group = ReentrantCallbackGroup()
        self.code = MoveItErrorCodes.SUCCESS
        self.plan_calls = 0
        self.goals = []
        self.joints = dict(SETTLED)
        self.permitted, self.stowed = True, False
        self.driver = 'ARMED'
        self.create_service(GetMotionPlan, '/plan_kinematic_path', self.plan, callback_group=group)
        self.server = ActionServer(self, ExecuteTrajectory, '/execute_trajectory', self.execute,
                                   goal_callback=lambda _: GoalResponse.ACCEPT,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.permit_pub = self.create_publisher(Bool, '/safety/arm_motion_permitted', 10)
        self.stow_pub = self.create_publisher(Bool, '/safety/arm_stowed', 10)
        self.driver_pub = self.create_publisher(
            String, '/safety/driver_state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.05, self.publish, callback_group=group)

    def plan(self, request, response):
        self.plan_calls += 1
        result = response.motion_plan_response
        result.error_code.val = self.code
        if self.code == MoveItErrorCodes.SUCCESS:
            start = JointTrajectoryPoint(positions=[0.0] * len(GROUP_JOINTS))
            end = JointTrajectoryPoint(positions=[1.0] * len(GROUP_JOINTS))
            end.time_from_start.sec = 1
            result.trajectory.joint_trajectory.joint_names = list(GROUP_JOINTS)
            result.trajectory.joint_trajectory.points = [start, end]
        return response

    def execute(self, goal_handle):
        self.goals.append(goal_handle.request.trajectory)
        goal_handle.succeed()
        result = ExecuteTrajectory.Result()
        result.error_code.val = MoveItErrorCodes.SUCCESS
        return result

    def publish(self):
        message = JointState(name=list(ARM_JOINTS),
                             position=[self.joints.get(name, 0.0) for name in ARM_JOINTS])
        message.header.stamp = self.get_clock().now().to_msg()
        self.joint_pub.publish(message)
        self.permit_pub.publish(Bool(data=self.permitted))
        self.stow_pub.publish(Bool(data=self.stowed))
        self.driver_pub.publish(String(data=self.driver))

    def destroy_node(self):
        self.server.destroy()
        return super().destroy_node()


@pytest.fixture
def graph():
    context = Context()
    rclpy.init(context=context)
    robot = FakeRobot(context)
    node = ArmRestRecovery(context=context, parameter_overrides=[
        Parameter('settle_sec', value=0.2), Parameter('cooldown_sec', value=0.0),
        Parameter('joint_state_max_age_sec', value=2.0), Parameter('plan_attempts', value=2),
        Parameter('service_timeout_sec', value=5.0)])
    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(robot)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    yield robot, node
    release_graph(executor=executor, thread=thread, nodes=(node, robot), context=context)


def test_a_settled_arm_is_planned_and_executed_to_travel_stow(graph):
    robot, _ = graph
    assert wait(lambda: len(robot.goals) == 1), 'the settled arm was never moved'
    trajectory = robot.goals[0].joint_trajectory
    assert list(trajectory.joint_names) == list(GROUP_JOINTS)
    # Once stowed, the same pose no longer triggers another attempt.
    robot.stowed = True
    time.sleep(1.5)
    assert len(robot.goals) == 1


def test_one_recovery_attempt_per_cooldown_and_no_more_after_three_failures(graph):
    robot, _ = graph
    robot.code = MoveItErrorCodes.PLANNING_FAILED
    assert wait(lambda: robot.plan_calls >= 2), 'the node did not try to plan'
    time.sleep(2.0)
    assert robot.goals == []
    # plan_attempts per attempt, three attempts, then the pose is given up.
    assert robot.plan_calls <= 3 * 2 + 2
    robot.stowed = True
    time.sleep(0.5)
    robot.stowed = False
    robot.code = MoveItErrorCodes.SUCCESS
    assert wait(lambda: len(robot.goals) == 1), 'stowing again did not clear the give-up state'


def test_a_pose_off_the_support_is_left_alone(graph):
    robot, _ = graph
    robot.joints = {**STOW, 'arm_shoulder_lift': -0.5}
    time.sleep(2.0)
    assert robot.plan_calls == 0 and robot.goals == []


def test_a_disarmed_driver_holds_the_goal_until_the_arm_is_armed(graph):
    robot, _ = graph
    robot.driver = 'DISARMED'
    time.sleep(2.0)
    # The driver aborts a disarmed goal, so no plan is requested and nothing is given up.
    assert robot.plan_calls == 0 and robot.goals == []
    robot.driver = 'ARMED'
    assert wait(lambda: len(robot.goals) == 1), 'arming the driver did not start the recovery'


def test_recovery_waits_for_arm_permission_and_defers_to_a_stowed_arm(graph):
    robot, _ = graph
    robot.permitted = False
    time.sleep(2.0)
    assert robot.plan_calls == 0
    robot.permitted, robot.stowed = True, True
    time.sleep(2.0)
    assert robot.plan_calls == 0
