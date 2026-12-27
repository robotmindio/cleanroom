#!/usr/bin/env python3
"""Arbitrate velocity sources before Nav2's collision monitor.

The hardware driver deliberately consumes only ``/cmd_vel_safe``.  This node
is the one accepted source of unfiltered velocity. It selects the fresh command
from the source authorized by the task gateway and sends it to the collision
monitor. It never preserves a stale command and rejects invalid
numeric values rather than allowing a lower layer to reinterpret them.

It is intentionally small: obstacle checking, braking, and footprint
projection remain Nav2 collision monitor's responsibility.  Keeping source
selection separate from that safety mechanism makes it possible for both
manual and autonomous commands to use exactly the same final collision path.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from lekiwi_rmf.motion_guards import lease_is_fresh, positive_seconds_ns, twist_is_finite


@dataclass(frozen=True)
class _Command:
    message: Twist
    received_at: int


def _zero_twist() -> Twist:
    return Twist()


class CmdVelMux(Node):
    """Apply the resource owner's source grant and the independent safety lease."""

    def __init__(self) -> None:
        super().__init__("cmd_vel_mux")
        self.declare_parameter("manual_topic", "/cmd_vel_manual")
        self.declare_parameter("navigation_topic", "/cmd_vel_smoothed")
        self.declare_parameter("skill_topic", "/cmd_vel_skill")
        self.declare_parameter("output_topic", "/cmd_vel_muxed")
        self.declare_parameter("manual_timeout", 0.25)
        self.declare_parameter("navigation_timeout", 0.50)
        self.declare_parameter("publish_frequency", 20.0)
        self.declare_parameter("permission_topic", "/safety/base_motion_permitted")
        # Bool has no source timestamp.  A transient-local sample is only a
        # restart convenience, never a permission lease: stop accepting motion
        # when the supervisor stops refreshing its decision. No default: the
        # lease comes from the supervisor's tracked profile via bringup.
        self.declare_parameter("permission_timeout", Parameter.Type.DOUBLE)

        manual_timeout = self._positive_seconds("manual_timeout")
        self._source_timeouts = {"manual": manual_timeout, "skill": manual_timeout,
                                 "navigation": self._positive_seconds("navigation_timeout")}
        self._permission_timeout_ns = self._positive_seconds("permission_timeout")
        publish_frequency = float(self.get_parameter("publish_frequency").value)
        if not math.isfinite(publish_frequency) or publish_frequency <= 0.0:
            raise ValueError("publish_frequency must be finite and positive")

        self._command: Optional[_Command] = None
        self._grant = None
        self._grant_received_at: Optional[int] = None
        self._grant_timeout_ns = 750_000_000
        self._manual_neutral_required = True
        self._last_source = "none"
        # Permission is deliberately default-deny. A transient-local supervisor
        # sample restores the latest decision when this node restarts.
        self._motion_permitted = False
        self._permission_received_at_ns: Optional[int] = None
        self._publisher = self.create_publisher(
            Twist, str(self.get_parameter("output_topic").value), 10
        )
        for source in self._source_timeouts:
            self.create_subscription(Twist, str(self.get_parameter(f"{source}_topic").value),
                                     lambda message, selected=source: self._command_callback(message, selected), 10)
        # Volatile reader: a latched ownership sample cannot start a new authority lease.
        self.create_subscription(String, '/robot/resources', self._authority_callback, 1)
        permission_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            Bool,
            str(self.get_parameter("permission_topic").value),
            self._permission_callback,
            permission_qos,
        )
        self.create_timer(1.0 / publish_frequency, self._publish_selected)

    def _positive_seconds(self, name: str) -> int:
        return positive_seconds_ns(float(self.get_parameter(name).value), name)

    def _authority_callback(self, message: String) -> None:
        now = time.monotonic_ns()
        grant = None
        try:
            if len(message.data) > 16_384:
                raise ValueError("resource state too large")
            document = json.loads(message.data)
            source = document['base_command_source']
            epoch = document['authority_epoch']
            holder = document['resources']['base']
            if (document['schema'] != 1 or source not in (*self._source_timeouts, 'none')
                    or not isinstance(epoch, str) or not epoch):
                raise ValueError("invalid command authority")
            identity = (holder['task_id'], holder['generation']) if holder is not None else None
            grant = (source, epoch, identity)
        except (KeyError, TypeError, ValueError, RecursionError) as error:
            self.get_logger().warning(f'invalid base command authority: {error}', throttle_duration_sec=5)
        if grant != self._grant or not lease_is_fresh(self._grant_received_at, self._grant_timeout_ns, now):
            self._command = None
            self._manual_neutral_required = True
        self._grant, self._grant_received_at = grant, now

    def _command_callback(self, message: Twist, source: str) -> None:
        now = time.monotonic_ns()
        if (self._grant is None or source != self._grant[0]
                or not lease_is_fresh(self._grant_received_at, self._grant_timeout_ns, now)
                or not self._motion_permitted
                or not lease_is_fresh(self._permission_received_at_ns, self._permission_timeout_ns, now)
                or not self._accept(message, source)):
            return
        if source == 'manual' and self._manual_neutral_required:
            if message != Twist():
                return
            self._manual_neutral_required = False
        self._command = _Command(message, now)

    def _permission_callback(self, message: Bool) -> None:
        self._motion_permitted = bool(message.data)
        self._permission_received_at_ns = time.monotonic_ns()

    def _accept(self, message: Twist, source: str) -> bool:
        if twist_is_finite(message):
            return True
        self.get_logger().warning(
            f"discarded non-finite {source} Twist", throttle_duration_sec=1.0
        )
        return False

    @staticmethod
    def _fresh(command: Optional[_Command], now: int, timeout_ns: int) -> bool:
        return command is not None and lease_is_fresh(command.received_at, timeout_ns, now)

    def selected_command(
        self, now: Optional[int] = None, permission_now: Optional[int] = None
    ) -> tuple[Twist, str]:
        """Return a current command; stale inputs always become an explicit stop."""

        current_time = time.monotonic_ns() if now is None else now
        # Require a recent decision even when DDS replays a latched sample.
        permission_fresh = lease_is_fresh(
            self._permission_received_at_ns, self._permission_timeout_ns, permission_now
        )
        if not self._motion_permitted or not permission_fresh:
            # Drop the cached true state as well as the selected command.  A
            # later supervisor callback may deliberately refresh it.
            self._motion_permitted = False
            self._command = None
            self._manual_neutral_required = True
            return _zero_twist(), "interlock"
        if self._grant is None or not lease_is_fresh(self._grant_received_at, self._grant_timeout_ns, current_time):
            self._command = None
            self._manual_neutral_required = True
            return _zero_twist(), "ownership_unavailable"
        source = self._grant[0]
        if source != 'none' and self._fresh(self._command, current_time, self._source_timeouts[source]):
            assert self._command is not None
            return self._command.message, source
        return _zero_twist(), "none"

    def _publish_selected(self) -> None:
        message, source = self.selected_command()
        if source != self._last_source:
            self.get_logger().info(f"velocity source switched to {source}")
            self._last_source = source
        try:
            self._publisher.publish(message)
        except RuntimeError:
            # ROS invalidates publishers before a spinning executor observes
            # SIGINT. A timer already in flight must not turn an otherwise
            # clean stack shutdown into a process failure.
            if rclpy.ok():
                raise


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[CmdVelMux] = None
    try:
        node = CmdVelMux()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
