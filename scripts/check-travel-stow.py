#!/usr/bin/env python3
"""Exit 0 only when fresh /joint_states put the arm where an unpowered arm can rest.

Anything that cuts arm torque runs this first. Two states qualify: the SRDF
travel_stow pose within the production supervisor's stow_tolerance, and any
folded pose in the support region the arm settles on (lekiwi_rmf.arm_rest_recovery),
because there the forearm pads already carry it. Everywhere else the unpowered
arm falls.
A message received after start whose stamp is at most --max-age old must carry
the arms joints. The gripper group is not required; it cannot fall onto anything.
Never commands motion.
"""

import argparse
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
import yaml
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from lekiwi_rmf.arm_rest_recovery import arm_rest
from lekiwi_rmf.motion_guards import (
    FUTURE_STAMP_TOLERANCE_NS,
    positive_seconds_ns,
    stamp_ns,
)

SEMANTIC = Path(__file__).resolve().parents[1] / "config" / "lekiwi.srdf"
TOLERANCE = yaml.safe_load((SEMANTIC.parent / "safety_production.yaml").read_text())[
    "safety_supervisor"]["ros__parameters"]["stow_tolerance"]


def travel_stow(path=SEMANTIC):
    states = ET.parse(path).getroot().findall("group_state[@name='travel_stow'][@group='arm']")
    if len(states) != 1:
        raise ValueError("config/lekiwi.srdf must define exactly one arm travel_stow")
    return {joint.get("name"): float(joint.get("value")) for joint in states[0].findall("joint")}


def stow_errors(stow, names, positions, tolerance=TOLERANCE):
    """Joints outside tolerance (or missing), as {name: error or None}."""
    if len(names) != len(positions) or len(names) != len(set(names)):
        return dict.fromkeys(stow)
    measured = dict(zip(names, positions))
    errors = {}
    for name, target in stow.items():
        if name not in measured:
            errors[name] = None
        elif not math.isfinite(measured[name]) or abs(measured[name] - target) > tolerance:
            errors[name] = measured[name] - target
    return errors


def rest_placement(names, positions):
    """The folded support the arm rests on, or ``None``."""
    if len(names) != len(positions) or len(names) != len(set(names)):
        return None
    measured = {name: float(position) for name, position in zip(names, positions)}
    if not all(math.isfinite(value) for value in measured.values()):
        return None
    return arm_rest(measured)


def fresh_joint_stamp(message, now_ns, max_age_ns):
    stamp = stamp_ns(message.header.stamp)
    return stamp > 0 and -FUTURE_STAMP_TOLERANCE_NS <= now_ns - stamp <= max_age_ns


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=20.0)
    parser.add_argument("--max-age", type=float, default=3.0)
    args = parser.parse_args()
    try:
        max_age_ns = positive_seconds_ns(args.max_age, "--max-age")
        positive_seconds_ns(args.timeout, "--timeout")
    except ValueError as error:
        parser.error(str(error))
    stow = travel_stow()
    rclpy.init()
    node = rclpy.create_node("travel_stow_check")
    received = []
    node.create_subscription(JointState, "/joint_states", received.append, qos_profile_sensor_data)
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            for message in received:
                if not fresh_joint_stamp(message, node.get_clock().now().nanoseconds, max_age_ns):
                    continue
                errors = stow_errors(stow, message.name, message.position)
                if not errors:
                    print("arm is in travel_stow")
                    return 0
                rest = rest_placement(message.name, message.position)
                if rest is not None:
                    measured = dict(zip(message.name, message.position))
                    print("arm rests on its folded support: " + ", ".join(
                        f"{name} {measured[name]:+.3f}" for name in rest))
                    return 0
                print("arm is not in travel_stow and not on its folded support: " + ", ".join(
                    f"{name} {'missing' if error is None else f'{error:+.3f} rad'}" for name, error in errors.items()),
                    file=sys.stderr)
                return 1
            received.clear()
        print(f"no fresh /joint_states within {args.timeout:.0f} s", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
