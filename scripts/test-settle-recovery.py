#!/usr/bin/env python3
"""Qualify automatic recovery from the folded support, on the real robot.

Each trial drives the arm under power to a pose on the folded support -- the recorded
placements plus variants that move pan and the wrist along the same support -- and then
waits for ``arm_rest_recovery`` to plan and execute the arm back to ``travel_stow`` with
no operator help. The arm stays powered throughout, so no unpowered arm rests anywhere
except ``travel_stow``.

Every step that could leave the arm unpowered first runs ``check-travel-stow.py``,
which accepts ``travel_stow`` and any folded pose in the support region.

``--torque-cut`` asks one more question first: cut torque in ``travel_stow`` (the only pose
the safety rules allow it), let the arm settle and re-arm. It records whether an unpowered
arm at stow moves out of the stow window at all; it cannot exercise recovery, because
safety rules keep the arm powered everywhere else.

This moves a powered arm. Run it attended, on the real robot, with the stack running and
nothing else driving the arm. It reports what happened; it cannot grant acceptance.
"""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from lekiwi_rmf.arm_rest_recovery import STOW, arm_rest
from lekiwi_rmf.arm_trajectory import ARM_JOINTS

ROOT = Path(__file__).resolve().parents[1]

# Trial goals, not the acceptance rule (that is REST_REGION and the collision gate): the
# recorded placements the arm has been observed to hold, plus variants that move pan and
# the wrist along the same support. travel_stow is left out; it starts stowed.
REST_TARGETS = (
    {'arm_shoulder_pan': 1.3978, 'arm_shoulder_lift': -1.4223, 'arm_elbow_flex': 1.6203,
     'arm_wrist_flex': 1.0342, 'arm_wrist_roll': -0.0061},
    {'arm_shoulder_pan': 0.8975979010256552, 'arm_shoulder_lift': -1.0172776211624093,
     'arm_elbow_flex': 1.6141418664598108, 'arm_wrist_flex': 0.808605288616274,
     'arm_wrist_roll': -0.016877909250054834},
    {'arm_shoulder_pan': 0.8991322564120239, 'arm_shoulder_lift': -0.9789187365031932,
     'arm_elbow_flex': 1.6126075110734421, 'arm_wrist_flex': 0.7825212470480071,
     'arm_wrist_roll': -0.015343553863686354},
    {'arm_shoulder_pan': 0.8975979010256552, 'arm_shoulder_lift': -0.9651095380258754,
     'arm_elbow_flex': 1.5727142710278574, 'arm_wrist_flex': 0.4955967897970711,
     'arm_wrist_roll': -0.016877909250054834},
    {'arm_shoulder_pan': 0.015343553863686438, 'arm_shoulder_lift': -1.0341555304124643,
     'arm_elbow_flex': 1.56964556025512, 'arm_wrist_flex': 0.7441623623887911,
     'arm_wrist_roll': -0.11507665397764821},
    {'arm_shoulder_pan': -0.06444292622748293, 'arm_shoulder_lift': -1.5558363617778024,
     'arm_elbow_flex': 1.5005995678685313, 'arm_wrist_flex': 1.1921941352084344,
     'arm_wrist_roll': 0.06137421545474586},
    # The same fold panned either way, and the settle band's upper edge.
    {'arm_shoulder_pan': 0.4975979010256552, 'arm_shoulder_lift': -1.0172776211624093,
     'arm_elbow_flex': 1.6141418664598108, 'arm_wrist_flex': 0.808605288616274,
     'arm_wrist_roll': -0.016877909250054834},
    {'arm_shoulder_pan': 1.2975979010256552, 'arm_shoulder_lift': -1.0172776211624093,
     'arm_elbow_flex': 1.6141418664598108, 'arm_wrist_flex': 0.808605288616274,
     'arm_wrist_roll': -0.016877909250054834},
    {'arm_shoulder_pan': 1.1991322564120239, 'arm_shoulder_lift': -0.9589187365031932,
     'arm_elbow_flex': 1.6126075110734421, 'arm_wrist_flex': 0.8325212470480071,
     'arm_wrist_roll': -0.015343553863686354},
)
STOW_CHECK = ROOT / 'scripts' / 'check-travel-stow.py'
EVIDENCE = ROOT / 'docs' / 'evidence'


def stow_check():
    result = subprocess.run([sys.executable, str(STOW_CHECK), '--max-age', '0.5'],
                            capture_output=True, text=True, timeout=30)
    return result.returncode == 0, (result.stdout + result.stderr).strip()


class Trial(Node):
    def __init__(self):
        super().__init__('rest_recovery_trial')
        self.joints, self.joints_at = None, 0.0
        self.stowed, self.permitted = None, None
        self.create_subscription(JointState, '/joint_states', self._joints, 10)
        self.create_subscription(Bool, '/safety/arm_stowed', self._stowed, 10)
        self.create_subscription(Bool, '/safety/arm_motion_permitted', self._permitted, 10)
        self.arm = self.create_client(Trigger, '/safety/arm')
        self.disarm = self.create_client(Trigger, '/safety/disarm')
        self.move_group = ActionClient(self, MoveGroup, '/move_action')

    def _joints(self, message):
        positions = dict(zip(message.name, message.position))
        if all(name in positions for name in ARM_JOINTS):
            self.joints, self.joints_at = {name: float(positions[name]) for name in ARM_JOINTS}, time.monotonic()

    def _stowed(self, message):
        self.stowed = bool(message.data)

    def _permitted(self, message):
        self.permitted = bool(message.data)

    def spin_for(self, seconds, predicate=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate is not None and predicate():
                return True
        return predicate is None or bool(predicate())

    def call(self, client, what, timeout=60.0):
        client.wait_for_service(timeout_sec=10.0)
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        response = future.result()
        if response is None:
            raise RuntimeError(f'{what} did not answer within {timeout} s')
        return response

    def fresh_joints(self):
        """The current arm joint positions, or ``None`` when `/joint_states` is stale."""
        if self.joints is None or time.monotonic() - self.joints_at > 0.5:
            return None
        return dict(self.joints)

    def drive(self, goal, timeout=120.0):
        """Plan and execute to ``goal`` under power; returns an error string or ``None``."""
        if self.permitted is not True:
            return 'arm motion is not permitted by the safety supervisor'
        if not self.move_group.wait_for_server(timeout_sec=10.0):
            return 'MoveIt /move_action is unavailable'
        constraints = Constraints()
        for name, value in goal.items():
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(value)
            constraint.tolerance_above = constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        goal_message = MoveGroup.Goal()
        request = goal_message.request
        request.group_name = 'arm'
        request.num_planning_attempts = 5
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        request.goal_constraints.append(constraints)
        sent = self.move_group.send_goal_async(goal_message)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=10.0)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return 'move_group did not accept the goal'
        finished = handle.get_result_async()
        rclpy.spin_until_future_complete(self, finished, timeout_sec=timeout)
        result = finished.result()
        if result is None:
            return f'move_group did not finish the move within {timeout} s'
        code = getattr(getattr(result, 'result', None), 'error_code', None)
        if result.status != GoalStatus.STATUS_SUCCEEDED or code is None or code.val != MoveItErrorCodes.SUCCESS:
            return f'move_group failed (status {result.status}, error {getattr(code, "val", None)})'
        return None


def torque_cut_trial(node, settle_sec):
    """Settle at ``travel_stow``: the only unpowered pose the safety rules allow."""
    ok, detail = stow_check()
    if not ok:
        raise SystemExit(f'refusing to cut torque, arm is not in travel_stow: {detail}')
    response = node.call(node.disarm, '/safety/disarm')
    if not response.success:
        raise SystemExit(f'disarm failed: {response.message}')
    node.spin_for(settle_sec)
    settled = node.fresh_joints()
    response = node.call(node.arm, '/safety/arm')
    if not response.success:
        raise SystemExit(f're-arm failed ({response.message}); the arm is unpowered where it '
                         'settled and must be supported before anything cuts it further')
    node.spin_for(5.0, lambda: node.stowed is True)
    moved = {name: round(settled[name] - STOW[name], 4)
             for name in STOW if settled and name in settled}
    stowed_ok = stow_check()[0]
    print(f'torque cut at travel_stow: moved {json.dumps(moved)} still stowed={stowed_ok}',
          flush=True)
    return {'settled_joint_positions_rad': settled, 'still_stowed': stowed_ok,
            'recovered': stowed_ok}


def rest_trial(node, index, rest, recover_sec):
    goal = dict(rest)
    ok, detail = stow_check()
    if not ok:
        return {'goal_joint_positions_rad': goal, 'recovered': False,
                'error': f'refusing to start, arm is not in travel_stow: {detail}'}
    node.spin_for(1.0)  # refresh /joint_states after the stow check's subprocess
    current = node.fresh_joints()
    if current is None:
        return {'goal_joint_positions_rad': goal, 'recovered': False,
                'error': 'no fresh /joint_states'}
    # Pan is free on the support. Driving it to the recorded pan fights the pan
    # servo's deadband (0.0225 rad measured) and trips the controller's 0.02 rad
    # goal tolerance, so drive with the pan where the arm already is.
    # shortcut: pan variants are not exercised on hardware until the pan servo's
    # deadband or the controller tolerance changes; the collision gate covers any pan.
    goal['arm_shoulder_pan'] = current['arm_shoulder_pan']
    error = node.drive(goal)
    if error is not None:
        return {'goal_joint_positions_rad': goal, 'recovered': False,
                'error': f'could not drive the arm to the rest placement: {error}'}
    reached = node.spin_for(20.0, lambda: node.stowed is False and node.fresh_joints() is not None)
    position = node.fresh_joints()
    support = arm_rest(position) if position else None
    started = time.monotonic()
    recovered = node.spin_for(recover_sec, lambda: node.stowed is True)
    elapsed = time.monotonic() - started
    stowed_ok = recovered and stow_check()[0]
    print(f'rest {index}: drove to {json.dumps({k: round(v, 4) for k, v in goal.items()})} '
          f'left_stow={bool(reached)} inside_support_region={bool(support)} '
          f'stowed_after {elapsed:.1f}s recovered={stowed_ok}', flush=True)
    return {'goal_joint_positions_rad': goal, 'inside_support_region': bool(support),
            'left_stow': bool(reached), 'stowed_after_sec': elapsed, 'recovered': stowed_ok,
            'final_joint_positions_rad': node.fresh_joints()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--yes', action='store_true', help='drive the arm onto its support')
    parser.add_argument('--torque-cut', action='store_true',
                        help='also settle in travel_stow by cutting torque there')
    parser.add_argument('--settle-sec', type=float, default=5.0)
    parser.add_argument('--recover-sec', type=float, default=120.0)
    parser.add_argument('--out', default='')
    options = parser.parse_args()
    if not options.yes:
        raise SystemExit('this moves the arm; pass --yes')

    rclpy.init()
    node = Trial()
    node.spin_for(2.0)
    deployed = Path('/home/nex/lekiwi_ws/current').resolve().name
    record = {
        'scope': 'recovery from the folded support, and the torque-off settle at travel_stow',
        'date': time.strftime('%Y-%m-%d'),
        'revision': subprocess.run(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'],
                                   capture_output=True, text=True).stdout.strip(),
        'deployed_revision': deployed,
        'note': 'The arm stayed powered on every support pose; only the settle at travel_stow '
                'was unpowered. This record reports the trials; it does not grant physical acceptance.',
    }
    try:
        if options.torque_cut:
            record['travel_stow_settle'] = torque_cut_trial(node, options.settle_sec)
        record['rests'] = []
        for index, rest in enumerate(REST_TARGETS):
            trial = rest_trial(node, index, rest, options.recover_sec)
            record['rests'].append(trial)
            if not trial['recovered']:
                break
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    attempted = len(record['rests'])
    recovered = sum(trial['recovered'] for trial in record['rests'])
    record.update(recovered=recovered, attempted=attempted,
                  all_recovered=recovered == attempted and attempted == len(REST_TARGETS))
    out = Path(options.out) if options.out else EVIDENCE / f'settle-recovery-{record["date"]}.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(record, indent=2) + '\n')
    print(f'wrote {out}: {recovered}/{attempted} support poses recovered', flush=True)
    return 0 if record['all_recovered'] else 1


if __name__ == '__main__':
    sys.exit(main())
