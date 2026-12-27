"""Unit checks for the command-source boundary before collision monitoring."""

import json
from math import nan
import time

from geometry_msgs.msg import Twist
from std_msgs.msg import String

from lekiwi_rmf.cmd_vel_mux import CmdVelMux, _Command
from lekiwi_rmf.motion_guards import lease_is_fresh, twist_is_finite


def _twist(x: float) -> Twist:
    message = Twist()
    message.linear.x = x
    return message


def _bare_mux() -> CmdVelMux:
    node = CmdVelMux.__new__(CmdVelMux)
    node._source_timeouts = {'manual': 250, 'skill': 250, 'navigation': 500}
    node._permission_timeout_ns = 500_000_000
    node._grant_timeout_ns = 750
    node._grant = ('manual', 'epoch-1', None)
    node._grant_received_at = 700
    node._command = None
    node._manual_neutral_required = False
    node._motion_permitted = True
    node._permission_received_at_ns = time.monotonic_ns()
    return node


def test_rejects_non_finite_values_in_unused_axes_too():
    message = _twist(0.1)
    message.angular.z = nan
    assert not twist_is_finite(message)


def _authority(source, epoch='epoch-1'):
    return String(data=json.dumps({'schema': 1, 'base_command_source': source,
                                  'authority_epoch': epoch, 'resources': {'base': None}}))


def test_manual_and_skill_cannot_override_the_navigation_owner(monkeypatch):
    node = _bare_mux()
    node._permission_received_at_ns = 900
    monkeypatch.setattr(time, 'monotonic_ns', lambda: 1_000)
    node._authority_callback(_authority('navigation'))
    node._command_callback(_twist(0.1), 'navigation')
    node._command_callback(_twist(0.2), 'manual')
    node._command_callback(_twist(0.3), 'skill')

    selected, source = node.selected_command(now=1_000)

    assert source == "navigation"
    assert selected.linear.x == 0.1


def test_expired_command_stops_without_selecting_another_source():
    node = _bare_mux()
    node._grant = ('navigation', 'epoch-1', None)
    node._command = _Command(_twist(0.1), 800)

    selected, source = node.selected_command(now=1_000)
    assert source == "navigation"
    assert selected.linear.x == 0.1

    selected, source = node.selected_command(now=1_301)
    assert source == "none"
    assert selected.linear.x == 0.0
    assert selected.linear.y == 0.0
    assert selected.angular.z == 0.0


def test_clock_rewind_never_revives_a_future_dated_command():
    node = _bare_mux()
    node._command = _Command(_twist(0.2), 1_001)

    selected, source = node.selected_command(now=1_000)

    assert source == "none"
    assert selected.linear.x == 0.0


def test_motion_interlock_overrides_fresh_commands():
    node = _bare_mux()
    node._command = _Command(_twist(0.2), 900)
    node._motion_permitted = False

    selected, source = node.selected_command(now=1_000)

    assert source == "interlock"
    assert selected.linear.x == 0.0


def test_transient_local_true_permission_expires_without_a_new_message():
    node = _bare_mux()
    received_at = 10_000
    node._permission_received_at_ns = received_at
    node._command = _Command(_twist(0.2), 900)

    selected, source = node.selected_command(
        now=1_000, permission_now=received_at + 500_000_001
    )

    assert source == "interlock"
    assert selected.linear.x == 0.0


def test_authority_change_clears_command_and_manual_requires_a_fresh_neutral(monkeypatch):
    node = _bare_mux()
    node._permission_received_at_ns = 900
    monkeypatch.setattr(time, 'monotonic_ns', lambda: 1_000)
    node._command_callback(_twist(0.2), 'manual')
    assert node.selected_command()[0].linear.x == 0.2
    node._authority_callback(_authority('navigation'))
    node._authority_callback(_authority('manual'))
    node._command_callback(_twist(0.2), 'manual')
    assert node.selected_command()[0].linear.x == 0
    node._command_callback(Twist(), 'manual')
    node._command_callback(_twist(0.1), 'manual')
    assert node.selected_command()[0].linear.x == 0.1


def test_fresh_opposite_source_cannot_replace_an_expired_ownership_grant():
    node = _bare_mux()
    node._command = _Command(_twist(0.2), 1_400)
    selected, source = node.selected_command(now=1_451)
    assert source == 'ownership_unavailable' and selected.linear.x == 0


def test_permission_callback_refreshes_receive_time():
    node = _bare_mux()
    node._permission_callback(type("BoolMessage", (), {"data": True})())

    assert node._motion_permitted is True
    assert lease_is_fresh(
        node._permission_received_at_ns, node._permission_timeout_ns
    )
