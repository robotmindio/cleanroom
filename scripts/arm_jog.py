#!/usr/bin/env python3
"""Send one small, explicit physical joint jog through the arm controller.

This is intentionally a command-line tool rather than automatic RViz-slider
execution: a slider emits many intermediate values and must never cause motion
without an operator's explicit confirmation.
"""

import argparse
import math
import sys
import time

import rclpy
from lekiwi_rmf.arm_jog_client import ArmJogClient
from lekiwi_rmf.arm_trajectory import JOINT_LIMITS


ALIASES = {
    "shoulder_pan": "arm_shoulder_pan",
    "shoulder_lift": "arm_shoulder_lift",
    "elbow_flex": "arm_elbow_flex",
    "wrist_flex": "arm_wrist_flex",
    "wrist_roll": "arm_wrist_roll",
    "gripper": "arm_gripper",
}


def current_position(node, joint, timeout=3.0):
    deadline = time.monotonic() + timeout
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        position = node.measured(joint)
        if position is not None:
            return position
    raise RuntimeError("no fresh joint state from the real robot")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Move exactly one real arm joint by a small delta through the safety-limited controller."
    )
    parser.add_argument("joint", choices=sorted(ALIASES), help="joint to move")
    parser.add_argument("delta", type=float, help="signed distance in radians (normally +0.1 or -0.1)")
    parser.add_argument("--duration", type=float, default=1.0, help="move duration in seconds (default: 1.0)")
    parser.add_argument("--yes", action="store_true", help="confirm this physical movement")
    args = parser.parse_args()
    if not math.isfinite(args.delta) or not 0.0 < abs(args.delta) <= 0.1:
        parser.error("delta must be finite, nonzero, and no larger than 0.1 rad")
    if not math.isfinite(args.duration) or not 0.5 <= args.duration <= 5.0:
        parser.error("--duration must be between 0.5 and 5.0 seconds")
    return args


def main():
    args = parse_args()
    joint = ALIASES[args.joint]
    rclpy.init()
    node = ArmJogClient("arm_jog")
    try:
        current = current_position(node, joint)
        target = current + args.delta
        lower, upper = JOINT_LIMITS.get(joint, (-math.inf, math.inf))
        if not lower <= target <= upper:
            raise RuntimeError(
                f"refusing: target {target:.3f} rad exceeds {joint} limit [{lower:.2f}, {upper:.2f}]"
            )
        print(f"{joint}: {current:.3f} -> {target:.3f} rad in {args.duration:.1f}s")
        if not args.yes:
            answer = input("This moves the physical robot. Type yes to continue: ").strip().lower()
            if answer != "yes":
                print("Cancelled; no command sent.")
                return 0
        task = node.submit(joint, target, args.duration)
        deadline = time.monotonic() + args.duration + 7.0
        while node.active is not None and time.monotonic() < deadline:
            task = node.status()
            if node.active is not None:
                time.sleep(0.1)
        if node.active is not None:
            raise RuntimeError(f"arm jog {node.active} did not confirm its stop")
        if task['state'] != 'succeeded':
            raise RuntimeError(task['detail'])
        print("Jog completed.")
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        print(f"arm jog: {error}", file=sys.stderr)
        return 1
    finally:
        try:
            if rclpy.ok():
                node.cancel_active()
        except RuntimeError as error:
            print(f"arm jog stop unconfirmed: {error}", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
