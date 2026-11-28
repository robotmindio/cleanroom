#!/usr/bin/env python3
"""Qualify automatic recovery: settle the arm by cutting torque, re-arm, and wait for the stow return.

Each trial starts in the accepted ``travel_stow`` posture, cuts torque through
``/safety/disarm``, lets the arm settle onto its supports, re-arms through ``/safety/arm`` and
waits for ``arm_rest_recovery`` to plan and execute the arm back to ``travel_stow``. Every cut is
preceded by the same fresh ``travel_stow`` check the deploy uses; a trial that is not stowed
never cuts torque.

This moves a powered arm and removes its torque. Run it attended, on the real robot, with the
stack running and nothing else driving the arm. It reports what happened; it cannot grant
acceptance on its own.
"""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from lekiwi_rmf.arm_rest_recovery import arm_rest
from lekiwi_rmf.arm_trajectory import ARM_JOINTS

ROOT = Path(__file__).resolve().parents[1]
STOW_CHECK = ROOT / 'scripts' / 'check-travel-stow.py'
EVIDENCE = ROOT / 'docs' / 'evidence'


def stow_check():
    result = subprocess.run([sys.executable, str(STOW_CHECK), '--max-age', '0.5'],
                            capture_output=True, text=True, timeout=30)
    return result.returncode == 0, (result.stdout + result.stderr).strip()


class Trial(Node):
    def __init__(self):
        super().__init__('settle_recovery_trial')
        self.joints, self.joints_at = None, 0.0
        self.stowed = None
        self.create_subscription(JointState, '/joint_states', self._joints, 10)
        self.create_subscription(Bool, '/safety/arm_stowed', self._stowed, 10)
        self.arm = self.create_client(Trigger, '/safety/arm')
        self.disarm = self.create_client(Trigger, '/safety/disarm')

    def _joints(self, message):
        positions = dict(zip(message.name, message.position))
        if all(name in positions for name in ARM_JOINTS):
            self.joints, self.joints_at = {name: float(positions[name]) for name in ARM_JOINTS}, time.monotonic()

    def _stowed(self, message):
        self.stowed = bool(message.data)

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


def one_trial(node, index, settle_sec, recover_sec):
    ok, detail = stow_check()
    if not ok:
        raise SystemExit(f'trial {index}: refusing to cut torque, arm is not in travel_stow: {detail}')
    response = node.call(node.disarm, '/safety/disarm')
    if not response.success:
        raise SystemExit(f'trial {index}: disarm failed: {response.message}')
    node.spin_for(settle_sec)
    if node.joints is None or time.monotonic() - node.joints_at > 1.0:
        raise SystemExit(f'trial {index}: no fresh /joint_states after the settle')
    settled = dict(node.joints)
    support = arm_rest(settled)
    response = node.call(node.arm, '/safety/arm')
    if not response.success:
        raise SystemExit(f'trial {index}: re-arm failed ({response.message}); the arm is unpowered '
                         'where it settled and must be supported before anything cuts it further')
    started = time.monotonic()
    node.spin_for(recover_sec, lambda: node.stowed is True)
    elapsed = time.monotonic() - started
    recovered = node.stowed is True
    final = dict(node.joints or {})
    stowed_ok = recovered and stow_check()[0]
    print(f'trial {index}: settled {json.dumps({k: round(v, 4) for k, v in settled.items()})} '
          f'support={bool(support)} re-arm->stowed {elapsed:.1f}s recovered={stowed_ok}', flush=True)
    return {'settled_joint_positions_rad': settled, 'inside_measured_rest_family': bool(support),
            'rearmed': True, 'stowed_after_sec': elapsed, 'recovered': stowed_ok,
            'final_joint_positions_rad': final}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--yes', action='store_true', help='cut arm torque')
    parser.add_argument('--trials', type=int, default=3)
    parser.add_argument('--settle-sec', type=float, default=5.0)
    parser.add_argument('--recover-sec', type=float, default=120.0)
    parser.add_argument('--out', default='')
    options = parser.parse_args()
    if not options.yes:
        raise SystemExit('this cuts arm torque; pass --yes')
    if options.trials < 1:
        raise SystemExit('trials must be at least one')

    rclpy.init()
    node = Trial()
    node.spin_for(2.0)
    trials = []
    try:
        for index in range(1, options.trials + 1):
            trials.append(one_trial(node, index, options.settle_sec, options.recover_sec))
            if not trials[-1]['recovered']:
                break
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    recovered = sum(trial['recovered'] for trial in trials)
    record = {
        'scope': 'attended torque-off settle and automatic return to travel_stow',
        'date': time.strftime('%Y-%m-%d'),
        'revision': subprocess.run(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'],
                                   capture_output=True, text=True).stdout.strip(),
        'trials': trials,
        'recovered': recovered,
        'attempted': len(trials),
        'all_recovered': recovered == len(trials) and len(trials) == options.trials,
        'note': 'Only the arm was unpowered, in travel_stow, with the base stopped. '
                'This record reports the trials; it does not grant physical acceptance.',
    }
    out = Path(options.out) if options.out else EVIDENCE / f'settle-recovery-{record["date"]}.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(record, indent=2) + '\n')
    print(f'wrote {out}: {recovered}/{len(trials)} trials recovered', flush=True)
    return 0 if record['all_recovered'] else 1


if __name__ == '__main__':
    sys.exit(main())