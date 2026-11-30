"""Each keyboard step stays inside the tracked joint limits and the driver's slow band."""

import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).parents[1]
SPEC = importlib.util.spec_from_file_location("arm_teleop", ROOT / "scripts/arm_teleop.py")
arm_teleop = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(arm_teleop)


def test_every_arm_joint_is_selectable_from_the_keyboard():
    assert set(arm_teleop.SELECT.values()) == set(arm_teleop.ARM_JOINTS)
    assert len(arm_teleop.SELECT) == len(arm_teleop.ARM_JOINTS)


@pytest.mark.parametrize("joint", arm_teleop.ARM_JOINTS)
def test_a_step_never_leaves_the_joint_limits(joint):
    lower, upper = arm_teleop.JOINT_LIMITS[joint]
    target = arm_teleop.clamped_target(joint, upper - 0.001, 0.1)
    assert lower <= target <= upper
    target = arm_teleop.clamped_target(joint, lower + 0.001, -0.1)
    assert lower <= target <= upper


def test_a_step_is_slow_but_never_instant():
    # The largest step keeps the joint at or below MAX_VELOCITY...
    assert arm_teleop.step_duration(max(arm_teleop.STEPS)) >= max(arm_teleop.STEPS) / arm_teleop.MAX_VELOCITY
    # ...and a tiny step still has time to execute.
    assert arm_teleop.step_duration(min(arm_teleop.STEPS)) == arm_teleop.MIN_DURATION


def test_a_goal_carries_one_joint_one_target_and_a_finite_duration():
    goal = arm_teleop.goal_for("arm_elbow_flex", -0.3, 0.4)
    assert goal.trajectory.joint_names == ["arm_elbow_flex"]
    (point,) = goal.trajectory.points
    assert list(point.positions) == [-0.3]
    assert point.time_from_start.sec == 0 and point.time_from_start.nanosec == 400_000_000
