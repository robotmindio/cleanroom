#!/usr/bin/env python3
"""Jog the arm from the keyboard while `scripts/record-episode.py` records a demonstration.

    ros2 run lekiwi_rmf arm_teleop.py

    1..6        select shoulder pan, shoulder lift, elbow, wrist flex, wrist roll, gripper
    left/right  step the selected joint down, up
    9/0         smaller, larger step          Ctrl-C  quit

Every step reserves the arm and base through the native task gateway before the driver
applies its arm permission, calibration, trajectory and workspace checks, and `/hardware/applied_command` records what the episode bag needs. The driver
holds the reached pose after each goal, so repeated keypresses walk the arm.

Arrows move and digits only select because the terminal repeats a held key: holding an
arrow jogs the joint, holding a digit never does.
"""
import sys
import termios
import tty

import rclpy

from lekiwi_rmf.arm_jog_client import ArmJogClient
from lekiwi_rmf.arm_trajectory import ARM_JOINTS, JOINT_LIMITS
from lekiwi_rmf.operator_io import read_key

SELECT = {str(index): name for index, name in enumerate(ARM_JOINTS, 1)}
SLOWER, FASTER = '9', '0'
STEPS = (0.01, 0.02, 0.05, 0.10)
DEFAULT_STEP = 2
# One step is a fraction of a second at well under the slowest joint limit.
MIN_DURATION = 0.3
MAX_VELOCITY = 0.2  # rad/s


def clamped_target(joint, position, delta):
    """The joint's measured position plus delta, inside its tracked limit."""
    lower, upper = JOINT_LIMITS[joint]
    return min(max(position + delta, lower), upper)


def step_duration(delta):
    """A duration that keeps one step below MAX_VELOCITY, never shorter than MIN_DURATION."""
    return max(MIN_DURATION, abs(delta) / MAX_VELOCITY)


class ArmTeleop(ArmJogClient):
    def __init__(self):
        super().__init__('arm_teleop')

    def jog(self, joint, delta):
        position = self.measured(joint)
        if position is None:
            print('no fresh joint state; no command sent\r')
            return
        try:
            self.submit(joint, clamped_target(joint, position, delta), step_duration(delta))
        except RuntimeError as error:
            print(f'arm step refused: {error}\r')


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
        try:
            if rclpy.ok():
                node.cancel_active()
        except RuntimeError as error:
            print(f'arm jog stop unconfirmed: {error}', file=sys.stderr)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        # Ctrl-C is SIGINT, so rclpy's own handler may have shut the context down already.
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
