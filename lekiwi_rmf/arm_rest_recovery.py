#!/usr/bin/env python3
"""Plan and execute the arm back to ``travel_stow`` after it settles on a rest support.

The driver holds the arm armed, so a power-up or a re-arm leaves it resting where it
fell. The base lease withholds motion while the arm is not stowed and the collision gate
now accepts the measured rest family, so the missing step is to ask MoveIt for the stow
motion. This node does only that, and only from the measured rest placements: it never
chases an arm that a task or an operator put somewhere on purpose.

The rest windows are the recorded settle family. They are a trigger, not a safety gate:
MoveIt still plans and validates the motion against the current scene, and the driver's
arm permission, the stow gate and the collision model stay unchanged.
"""

import math
import threading
import time

from action_msgs.msg import GoalStatus
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetMotionPlan
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from lekiwi_rmf.arm_trajectory import ARM_JOINTS
from lekiwi_rmf.motion_constraints import group_states
from lekiwi_rmf.object_cameras import config_directory

GROUP = 'arm'
GROUP_JOINTS = tuple(name for name in ARM_JOINTS if name != 'arm_gripper')
STOW = group_states((config_directory() / 'lekiwi.srdf').read_text())[GROUP]['travel_stow']

# The measured settle family: the servo corner support
# (docs/evidence/shoulder-servo-support-20261127.json), the three-contact and the
# operator-repositioned folds (docs/evidence/supported-fold-20261128.json) and the
# gravity-supported posture (docs/evidence/supported-rest-20261116.json). Pan is shared
# by every support, so it is free; the bounds cover the settle band the collision gate
# accepts, not a single recorded placement.
RESTS = (
    {'arm_shoulder_lift': -1.0172776211624093, 'arm_elbow_flex': 1.6141418664598108,
     'arm_wrist_flex': 0.808605288616274, 'arm_wrist_roll': -0.016877909250054834},
    {'arm_shoulder_lift': -0.9789187365031932, 'arm_elbow_flex': 1.6126075110734421,
     'arm_wrist_flex': 0.7825212470480071, 'arm_wrist_roll': -0.015343553863686354},
    {'arm_shoulder_lift': -0.9651095380258754, 'arm_elbow_flex': 1.5727142710278574,
     'arm_wrist_flex': 0.4955967897970711, 'arm_wrist_roll': -0.016877909250054834},
    {'arm_shoulder_lift': -1.4223, 'arm_elbow_flex': 1.6203,
     'arm_wrist_flex': 1.0342, 'arm_wrist_roll': -0.0061},
    # The settle the arm bottoms out in after sliding past the loaded settle
    # (docs/evidence/settled-rest-20261129.json): 0.24 rad below travel_stow.
    {'arm_shoulder_lift': -1.5558363617778024, 'arm_elbow_flex': 1.5005995678685313,
     'arm_wrist_flex': 1.1921941352084344, 'arm_wrist_roll': 0.06137421545474586},
)
REST_BOUNDS = {'arm_shoulder_lift': 0.15, 'arm_elbow_flex': 0.07,
               'arm_wrist_flex': 0.12, 'arm_wrist_roll': 0.15}


def arm_rest(positions):
    """The measured rest the arm is settled in, or ``None``."""
    if not all(name in positions for name in REST_BOUNDS):
        return None
    for rest in RESTS:
        if all(abs(positions[name] - rest[name]) <= REST_BOUNDS[name] for name in REST_BOUNDS):
            return rest
    return None


def stow_request(positions):
    """A MoveIt plan request from the settled arm to ``travel_stow``."""
    request = GetMotionPlan.Request()
    plan = request.motion_plan_request
    plan.group_name = GROUP
    plan.num_planning_attempts = 1
    plan.allowed_planning_time = 5.0
    plan.max_velocity_scaling_factor = 0.1
    plan.max_acceleration_scaling_factor = 0.1
    start = RobotState()
    start.joint_state.name = list(GROUP_JOINTS)
    start.joint_state.position = [float(positions[name]) for name in GROUP_JOINTS]
    plan.start_state = start
    constraints = Constraints()
    for name in GROUP_JOINTS:
        constraint = JointConstraint()
        constraint.joint_name = name
        constraint.position = float(STOW[name])
        constraint.tolerance_above = constraint.tolerance_below = 0.01
        constraint.weight = 1.0
        constraints.joint_constraints.append(constraint)
    plan.goal_constraints.append(constraints)
    return request


class ArmRestRecovery(Node):
    def __init__(self, **kwargs):
        super().__init__('arm_rest_recovery', **kwargs)
        self.declare_parameter('enabled', True)
        self.declare_parameter('settle_sec', 3.0)
        self.declare_parameter('cooldown_sec', 30.0)
        self.declare_parameter('joint_state_max_age_sec', 0.5)
        self.declare_parameter('plan_attempts', 5)
        self.declare_parameter('service_timeout_sec', 20.0)
        value = self.get_parameter
        self._enabled = bool(value('enabled').value)
        self._settle = float(value('settle_sec').value)
        self._cooldown = float(value('cooldown_sec').value)
        self._joint_age = float(value('joint_state_max_age_sec').value)
        self._plan_attempts = int(value('plan_attempts').value)
        self._timeout = float(value('service_timeout_sec').value)
        if min(self._settle, self._cooldown, self._joint_age, self._timeout) < 0 or self._plan_attempts < 1:
            raise ValueError('durations must be non-negative and plan_attempts at least one')

        self._lock = threading.Lock()
        self._joints = None
        self._joints_at = 0.0
        self._permitted = None
        self._stowed = None
        self._armed = None
        self._last_pose = None
        self._stable_since = None
        self._last_attempt = 0.0
        self._attempts = 0
        self._blocked_pose = None
        self._recovering = False
        self._worker = None

        group = ReentrantCallbackGroup()
        self._plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path', callback_group=group)
        self._execute_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory', callback_group=group)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10, callback_group=group)
        self.create_subscription(Bool, '/safety/arm_motion_permitted', self._on_permitted, 10, callback_group=group)
        self.create_subscription(Bool, '/safety/arm_stowed', self._on_stowed, 10, callback_group=group)
        self.create_subscription(String, '/safety/driver_state', self._on_driver_state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                 callback_group=group)
        self.create_timer(0.5, self._tick, callback_group=group)
        self.get_logger().info('arm rest recovery ' + ('enabled' if self._enabled else 'disabled'))

    # ------------------------------------------------------------ inputs

    def _on_joints(self, message):
        positions = dict(zip(message.name, message.position))
        if not all(name in positions and math.isfinite(positions[name]) for name in GROUP_JOINTS):
            return
        with self._lock:
            self._joints, self._joints_at = {name: float(positions[name]) for name in GROUP_JOINTS}, time.monotonic()

    def _on_permitted(self, message):
        with self._lock:
            self._permitted = bool(message.data)

    def _on_driver_state(self, message):
        with self._lock:
            self._armed = message.data == 'ARMED'

    def _on_stowed(self, message):
        with self._lock:
            self._stowed = bool(message.data)
            if self._stowed:
                self._attempts, self._blocked_pose = 0, None

    # ------------------------------------------------------------ decision

    def _ready(self):
        """The settled rest to recover from, or ``None`` while recovery must wait."""
        now = time.monotonic()
        with self._lock:
            # A disarmed driver aborts the goal; wait for ARMED instead of spending attempts.
            if (not self._enabled or self._recovering or self._permitted is not True
                    or self._armed is not True or self._stowed is not False or self._joints is None
                    or now - self._joints_at > self._joint_age):
                return None
            rest = arm_rest(self._joints)
            if rest is None:
                self._stable_since = None
                return None
            pose = tuple(self._joints[name] for name in GROUP_JOINTS)
            if self._last_pose is None or any(abs(a - b) > 0.005 for a, b in zip(pose, self._last_pose)):
                self._last_pose, self._stable_since = pose, now
                return None
            if now - self._stable_since < self._settle:
                return None
            if self._blocked_pose is not None and all(
                    abs(a - b) <= 0.02 for a, b in zip(pose, self._blocked_pose)):
                return None
            if self._attempts >= 3 or now - self._last_attempt < self._cooldown:
                return None
            self._recovering = True
            self._last_attempt = now
            return dict(self._joints)

    def _tick(self):
        positions = self._ready()
        if positions is None:
            return
        self._worker = threading.Thread(target=self._recover, args=(positions,), daemon=True)
        self._worker.start()

    # ------------------------------------------------------------ recovery

    def _recover(self, positions):
        try:
            planned = failed = None
            for _ in range(self._plan_attempts):
                planned, failed = self._plan(positions)
                if planned is not None:
                    break
            if planned is None:
                self._failed(f'MoveIt returned error {failed} on every plan attempt', positions)
                return
            executed, failed = self._execute(planned)
            if not executed:
                self._failed(f'execution failed: {failed}', positions)
                return
            self.get_logger().info('arm returned to travel_stow after settling on a rest support')
            with self._lock:
                self._attempts, self._blocked_pose = 0, None
        finally:
            with self._lock:
                self._recovering = False

    def _failed(self, detail, positions):
        with self._lock:
            self._attempts += 1
            if self._attempts >= 3:
                self._blocked_pose = tuple(positions[name] for name in GROUP_JOINTS)
        self.get_logger().warn(f'arm rest recovery failed: {detail}; the arm stays where it is')

    def _call(self, client, request, what):
        if not client.service_is_ready():
            raise RuntimeError(f'{what} is not available')
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self._timeout):
            client.remove_pending_request(future)
            raise RuntimeError(f'{what} did not answer within {self._timeout} s')
        return future.result()

    def _plan(self, positions):
        response = self._call(self._plan_client, stow_request(positions), 'MoveIt motion planning (/plan_kinematic_path)')
        result = response.motion_plan_response
        if result.error_code.val != MoveItErrorCodes.SUCCESS or not result.trajectory.joint_trajectory.points:
            return None, result.error_code.val
        return result.trajectory, None

    def _execute(self, trajectory):
        if not self._execute_client.wait_for_server(timeout_sec=5.0):
            return False, 'executor unavailable'
        sent, handle = threading.Event(), {}
        self._execute_client.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory)).add_done_callback(
            lambda future: (handle.update(goal=future.result()), sent.set()))
        if not sent.wait(10.0):
            return False, 'goal not accepted in time'
        goal = handle.get('goal')
        if goal is None or not goal.accepted:
            return False, 'goal rejected'
        points = trajectory.joint_trajectory.points
        duration = points[-1].time_from_start.sec + points[-1].time_from_start.nanosec / 1e9
        done, result = threading.Event(), {}
        goal.get_result_async().add_done_callback(lambda future: (result.update(value=future.result()), done.set()))
        if not done.wait(duration + 30.0):
            return False, 'execution did not finish in time'
        value = result.get('value')
        if value is None or value.status != GoalStatus.STATUS_SUCCEEDED:
            return False, f'action status {getattr(value, "status", None)}'
        if value.result.error_code.val != MoveItErrorCodes.SUCCESS:
            return False, f'MoveIt error {value.result.error_code.val}'
        return True, None


def main(args=None):
    rclpy.init(args=args)
    node = ArmRestRecovery()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node._worker is not None:
            node._worker.join(timeout=5.0)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
