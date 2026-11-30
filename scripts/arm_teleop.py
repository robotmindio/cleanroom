#!/usr/bin/env python3
"""Jog the arm from the keyboard while `scripts/record-episode.py` records a demonstration.

    ros2 run lekiwi_rmf arm_teleop.py

    1..6        select shoulder pan, shoulder lift, elbow, wrist flex, wrist roll, gripper
    left/right  step the selected joint down, up
    9/0         smaller, larger step          Ctrl-C  quit

Every step is one short FollowJointTrajectory goal on the driver's guarded action, so the
arm permission lease, calibration, joint limits, trajectory validation and workspace stop
all apply, and `/hardware/applied_command` records what the episode bag needs. The driver
holds the reached pose after each goal, so repeated keypresses walk the arm.

Arrows move and digits only select because the terminal repeats a held key: holding an
arrow jogs the joint, holding a digit never does.
"""
import os
import select
import sys
import termios
import time
import tty

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from lekiwi_rmf.arm_trajectory import ARM_JOINTS, JOINT_LIMITS

ACTION = '/arm_controller/follow_joint_trajectory'
SELECT = {str(index): name for index, name in enumerate(ARM_JOINTS, 1)}
SLOWER, FASTER = '9', '0'
STEPS = (0.01, 0.02, 0.05, 0.10)
DEFAULT_STEP = 2
# One step is a fraction of a second at well under the slowest joint limit.
MIN_DURATION = 0.3
MAX_VELOCITY = 0.2  # rad/s
FRESH_JOINT_STATE_SEC = 1.0


def read_key(timeout):
    """One keypress, or None if nothing arrives within timeout seconds.

    The same reader as `scripts/teleop.py`: the file descriptor rather than sys.stdin,
    because Python's buffer would swallow the tail of an arrow key's escape sequence.
    """
    if not select.select([sys.stdin], [], [], timeout)[0]:
        return None
    key = os.read(sys.stdin.fileno(), 3).decode(errors='ignore')
    if key.startswith('\x1bO'):  # some terminals put the cursor keys in application mode
        key = '\x1b[' + key[2:]
    return key


def clamped_target(joint, position, delta):
    """The joint's measured position plus delta, inside its tracked limit."""
    lower, upper = JOINT_LIMITS[joint]
    return min(max(position + delta, lower), upper)


def step_duration(delta):
    """A duration that keeps one step below MAX_VELOCITY, never shorter than MIN_DURATION."""
    return max(MIN_DURATION, abs(delta) / MAX_VELOCITY)


def goal_for(joint, target, duration):
    return FollowJointTrajectory.Goal(trajectory=JointTrajectory(
        joint_names=[joint],
        points=[JointTrajectoryPoint(
            positions=[target],
            time_from_start=Duration(sec=int(duration), nanosec=int((duration % 1) * 1e9)))],
    ))


class ArmTeleop(Node):
    def __init__(self):
        super().__init__('arm_teleop')
        self.positions = {}
        self.received_at = 0.0
        self.create_subscription(JointState, '/joint_states', self._joint_state, 10)
        self.client = ActionClient(self, FollowJointTrajectory, ACTION)

    def _joint_state(self, message):
        self.positions.update(zip(message.name, message.position))
        self.received_at = time.monotonic()

    def measured(self, joint):
        """The measured position of `joint`, or None when the sample is stale."""
        if joint not in self.positions or time.monotonic() - self.received_at > FRESH_JOINT_STATE_SEC:
            return None
        return self.positions[joint]

    def jog(self, joint, delta):
        position = self.measured(joint)
        if position is None:
            print('no fresh joint state; no command sent\r')
            return
        if not self.client.server_is_ready():
            print('arm controller unavailable; is the stack up and the driver armed?\r')
            return
        future = self.client.send_goal_async(goal_for(joint, clamped_target(joint, position, delta),
                                                      step_duration(delta)))
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        handle = future.result() if future.done() else None
        if handle is None or not handle.accepted:
            print('arm controller rejected the step; check that the driver is armed and permitted\r')


def main():
    rclpy.init()
    node = ArmTeleop()
    settings = termios.tcgetattr(sys.stdin)
    selected = ARM_JOINTS[0]
    size = DEFAULT_STEP
    try:
        tty.setcbreak(sys.stdin.fileno())
        print(__doc__.split('\n\n')[2])  # the key table, which is also the help above
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            key = read_key(0.05)
            if key == '\x03':  # cbreak leaves Ctrl-C to us
                break
            if key in SELECT:
                selected = SELECT[key]
                print(f'joint {selected}\r')
            elif key == SLOWER:
                size = max(0, size - 1)
                print(f'step {STEPS[size]:.2f} rad\r')
            elif key == FASTER:
                size = min(len(STEPS) - 1, size + 1)
                print(f'step {STEPS[size]:.2f} rad\r')
            elif key in ('\x1b[D', '\x1b[C'):
                node.jog(selected, -STEPS[size] if key == '\x1b[D' else STEPS[size])
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        # Ctrl-C is SIGINT, so rclpy's own handler may have shut the context down already.
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
