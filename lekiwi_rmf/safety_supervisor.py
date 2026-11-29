#!/usr/bin/env python3
"""Continuously arbitrate base and arm motion permissions.

Readiness gates answer whether a dependency became available once.  This node
answers the different, safety-relevant question: are all configured inputs
healthy *now*?  Missing and stale required inputs deny motion, and a fault
observed after startup latches until an explicit reset while the robot is
healthy and disarmed.

The ROS wrapper deliberately uses standard messages so deployments can wire a
hardware safety controller, BMS, or bumper bridge without a repository-specific
message package.  The pure :class:`SafetyStateMachine` is directly unit-testable.
"""

from __future__ import annotations

import math
import struct
import time
from pathlib import Path
from typing import Optional

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan, PointCloud2, PointField
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from lekiwi_rmf.arm_trajectory import ARM_JOINTS
from lekiwi_rmf.motion_guards import (
    positive_seconds_ns, stamp_ns,
)
from lekiwi_rmf.safety_acceptance import installed_hardware, validate_acceptance_file
from lekiwi_rmf.scan_self_filter import parse_sectors
from lekiwi_rmf.safety_state import Requirement, SafetyStateMachine, permit_unless_strict


def _valid_scan_ranges(message: LaserScan, minimum_valid_fraction: float) -> bool:
    """Reject empty, corrupt, and effectively blind scans."""
    if not message.ranges:
        return False
    finite_returns = 0
    for value in message.ranges:
        value = float(value)
        if math.isinf(value) and value > 0.0:
            continue
        if not math.isfinite(value) or value < message.range_min or value > message.range_max:
            return False
        finite_returns += 1
    return finite_returns / len(message.ranges) >= minimum_valid_fraction


def _scan_masked_angle(path: str) -> float:
    """Angular coverage hidden by the tracked robot-body scan filter."""
    if not path:
        return 0.0
    try:
        params = yaml.safe_load(Path(path).read_text(encoding="utf-8"))[
            "scan_self_filter"
        ]["ros__parameters"]
        sectors = parse_sectors(*(params[name] for name in (
            "body_start_deg", "body_end_deg", "body_max_range_m"
        )))
    except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as error:
        raise ValueError(f"invalid scan self-mask {path}: {error}") from error
    return math.radians(sum(
        (end - start) % 360.0 for start, end, reach in sectors if reach > 0.0
    ))


def _point_field_format(field: PointField) -> tuple[str, int] | None:
    if field.count != 1:
        return None
    if field.datatype == PointField.FLOAT32:
        return "f", 4
    if field.datatype == PointField.FLOAT64:
        return "d", 8
    return None


def _depth_layout(message: PointCloud2) -> list[tuple[int, str]] | None:
    """Validate XYZ storage, including a measured frame with no returns."""
    if (
        message.height <= 0 or message.point_step <= 0
        or message.row_step < message.width * message.point_step
        or len(message.data) < message.height * message.row_step
    ):
        return None
    fields = {field.name: field for field in message.fields}
    layouts: list[tuple[int, str]] = []
    for name in ("x", "y", "z"):
        field = fields.get(name)
        if field is None:
            return None
        field_format = _point_field_format(field)
        if field_format is None:
            return None
        code, size = field_format
        if field.offset < 0 or field.offset + size > message.point_step:
            return None
        layouts.append((int(field.offset), code))
    return layouts


def _valid_depth_points(
    message: PointCloud2,
    minimum_valid_points: int,
    minimum_valid_fraction: float,
    minimum_range: float,
    maximum_range: float,
    maximum_samples: int = 1024,
) -> bool:
    """Validate the layout and sampled XYZ content of a depth point cloud."""
    point_count = int(message.width) * int(message.height)
    layouts = _depth_layout(message)
    if layouts is None or point_count < minimum_valid_points:
        return False

    sample_count = min(point_count, maximum_samples)
    required = max(
        minimum_valid_points,
        math.ceil(sample_count * minimum_valid_fraction),
    )
    endian = ">" if message.is_bigendian else "<"
    valid = 0
    for sample in range(sample_count):
        linear_index = sample * point_count // sample_count
        row, column = divmod(linear_index, int(message.width))
        base = row * int(message.row_step) + column * int(message.point_step)
        try:
            x, y, z = (
                struct.unpack_from(endian + code, message.data, base + offset)[0]
                for offset, code in layouts
            )
        except (struct.error, TypeError):
            return False
        if all(math.isfinite(value) for value in (x, y, z)):
            distance = math.sqrt(x * x + y * y + z * z)
            if minimum_range <= distance <= maximum_range:
                valid += 1
                if valid >= required:
                    return True
    return False


def _valid_battery(
    message: BatteryState,
    minimum_voltage: float,
    minimum_percentage: float,
) -> bool:
    if not math.isfinite(message.voltage) or message.voltage < minimum_voltage:
        return False
    # REP-147 uses NaN, not negative values or infinity, for an unknown SOC.
    if math.isnan(message.percentage):
        return True
    return (
        math.isfinite(message.percentage)
        and 0.0 <= message.percentage <= 1.0
        and message.percentage >= minimum_percentage
    )


class SafetySupervisor(Node):
    """ROS health adapters around :class:`SafetyStateMachine`."""

    def __init__(self) -> None:
        super().__init__("safety_supervisor")
        self.declare_parameter("publish_frequency", 20.0)
        self.declare_parameter("sensor_timeout", 0.75)
        self.declare_parameter("depth_timeout", 0.75)
        self.declare_parameter("state_timeout", 1.0)
        # Consumers use this receive-time lease because Bool has no source
        # timestamp. Keep it shorter than the supervisor's input deadline so
        # a stopped publisher fails closed before a normal state timeout.
        self.declare_parameter("permission_timeout", 0.5)
        self.declare_parameter("battery_timeout", 2.0)
        self.declare_parameter("require_scan", True)
        # false (default, domestic robot): missing or unhealthy inputs still withhold the
        # motion scope they gate, but nothing latches -- permission returns by itself when
        # the input recovers -- and an armed driver is reported as ARMED instead of a
        # startup state (see permit_unless_strict). true (larger robots): a fault after
        # readiness latches and denies all motion until /safety/reset_fault.
        self.declare_parameter("strict", False)
        self.declare_parameter("require_driver_state", True)
        self.declare_parameter("require_full_scan", True)
        self.declare_parameter("minimum_scan_coverage", 6.0)
        self.declare_parameter("scan_self_mask_file", "")
        self.declare_parameter("minimum_scan_valid_fraction", 0.05)
        self.declare_parameter("require_depth", True)
        self.declare_parameter("minimum_depth_valid_points", 16)
        self.declare_parameter("minimum_depth_valid_fraction", 0.01)
        self.declare_parameter("minimum_depth_range", 0.05)
        self.declare_parameter("maximum_depth_range", 10.0)
        self.declare_parameter("require_bumper", True)
        self.declare_parameter("require_estop", True)
        self.declare_parameter("require_battery", True)
        self.declare_parameter("require_motor_health", True)
        self.declare_parameter("require_odometry", True)
        self.declare_parameter("require_imu", True)
        self.declare_parameter("require_joint_states", True)
        self.declare_parameter("require_arm_workspace", True)
        self.declare_parameter("arm_workspace_topic", "/safety/arm_workspace_clear")
        self.declare_parameter("minimum_battery_voltage", 10.5)
        self.declare_parameter("minimum_battery_percentage", 0.10)
        self.declare_parameter("stow_tolerance", 0.08)
        self.declare_parameter("stow_joint_names", list(ARM_JOINTS))
        self.declare_parameter("stow_joint_positions", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("require_acceptance", True)
        self.declare_parameter("bounded_base_test", False)
        # TEST ONLY (qualification_mode:=true): relaxes the scan/depth gates for a
        # test battery, never a production launch. Marked on safety/test_mode and
        # in diagnostics so a permissive run is never mistaken for qualified.
        self.declare_parameter("qualification_mode", False)
        self.declare_parameter("acceptance_file", "")
        self.declare_parameter("nav2_params_file", "")

        # Read once: fault latching is fixed at construction, so permission
        # enforcement must not change independently at runtime.
        self._strict = bool(self.get_parameter("strict").value)
        self._bounded_base_test = bool(self.get_parameter("bounded_base_test").value)
        self._qualification_mode = bool(self.get_parameter("qualification_mode").value)
        if self._qualification_mode:
            self.get_logger().warn(
                "qualification_mode: scan/depth freshness gates are relaxed for testing; "
                "this launch is NOT production-qualified"
            )
        sensor_timeout = positive_seconds_ns(float(self.get_parameter("sensor_timeout").value), "sensor_timeout")
        depth_timeout = positive_seconds_ns(float(self.get_parameter("depth_timeout").value), "depth_timeout")
        state_timeout = positive_seconds_ns(float(self.get_parameter("state_timeout").value), "state_timeout")
        permission_timeout = positive_seconds_ns(
            float(self.get_parameter("permission_timeout").value), "permission_timeout"
        )
        if permission_timeout >= state_timeout:
            raise ValueError("permission_timeout must be shorter than state_timeout")
        battery_timeout = positive_seconds_ns(float(self.get_parameter("battery_timeout").value), "battery_timeout")
        requirements: dict[str, Requirement] = {"clock": Requirement(permission_timeout)}
        self._last_ros_ns: int | None = None
        require_driver_state = bool(self.get_parameter("require_driver_state").value)
        if require_driver_state:
            requirements["driver"] = Requirement(state_timeout)
        if self.get_parameter("require_scan").value:
            requirements["scan"] = Requirement(sensor_timeout, base=True, arm=False)
        if self.get_parameter("require_depth").value:
            # The sideways Astra cannot measure nearby walls; lidar guards the base.
            requirements["depth_stream"] = Requirement(depth_timeout, base=True, arm=False)
            requirements["depth"] = Requirement(depth_timeout, base=False, arm=True, tolerate_invalid=True)
        if self.get_parameter("require_bumper").value:
            requirements["bumper"] = Requirement(state_timeout)
        if self.get_parameter("require_estop").value:
            requirements["estop"] = Requirement(state_timeout)
        if self.get_parameter("require_battery").value:
            requirements["battery"] = Requirement(battery_timeout)
        if self.get_parameter("require_motor_health").value:
            requirements["motor_health"] = Requirement(battery_timeout)
        if self.get_parameter("require_odometry").value:
            requirements["odometry"] = Requirement(state_timeout, base=True, arm=False)
        if self.get_parameter("require_imu").value:
            requirements["imu"] = Requirement(state_timeout, base=True, arm=False)
        require_joint_states = bool(self.get_parameter("require_joint_states").value)
        if require_joint_states:
            requirements["joints"] = Requirement(state_timeout)
        if bool(self.get_parameter("require_arm_workspace").value):
            requirements["arm_workspace"] = Requirement(
                state_timeout, base=False, arm=True
            )

        stow_names = tuple(self.get_parameter("stow_joint_names").value)
        stow_positions = tuple(
            float(value) for value in self.get_parameter("stow_joint_positions").value
        )
        self._stow = dict(zip(stow_names, stow_positions))
        if (
            not self._stow
            or len(stow_names) != len(stow_positions)
            or len(self._stow) != len(stow_names)
            or not all(math.isfinite(value) for value in self._stow.values())
        ):
            raise ValueError("stow joint names and positions must be non-empty and one-to-one")

        self._machine = SafetyStateMachine(
            requirements,
            driver_state="DISARMED" if require_driver_state else "ARMED",
            arm_stowed=not require_joint_states,
            latch_faults=self._strict,
            driver_state_required=require_driver_state,
        )
        self._last_arm_permitted: bool | None = None
        if self._bounded_base_test:
            requirements["base_test"] = Requirement(250_000_000, base=True, arm=False)
            self.create_subscription(Bool, "/safety/base_test_active", self._on_base_test, 1)
        elif bool(self.get_parameter("require_acceptance").value):
            requirements["acceptance"] = Requirement(2**62, base=True, arm=False)
            healthy, detail = validate_acceptance_file(
                str(self.get_parameter("acceptance_file").value),
                str(self.get_parameter("nav2_params_file").value),
                self._stow,
                installed_hardware({name: self.get_parameter(name).value for name in (
                    "require_bumper", "require_imu", "require_battery")}),
            )
            self._machine.update("acceptance", healthy, 0, detail)
        self._minimum_scan_coverage = float(self.get_parameter("minimum_scan_coverage").value)
        self._scan_masked_angle = _scan_masked_angle(
            str(self.get_parameter("scan_self_mask_file").value)
        )
        self._require_full_scan = bool(self.get_parameter("require_full_scan").value)
        self._minimum_scan_valid_fraction = float(
            self.get_parameter("minimum_scan_valid_fraction").value
        )
        self._minimum_depth_valid_points = int(
            self.get_parameter("minimum_depth_valid_points").value
        )
        self._minimum_depth_valid_fraction = float(
            self.get_parameter("minimum_depth_valid_fraction").value
        )
        self._minimum_depth_range = float(self.get_parameter("minimum_depth_range").value)
        self._maximum_depth_range = float(self.get_parameter("maximum_depth_range").value)
        if not 0.0 < self._minimum_scan_valid_fraction <= 1.0:
            raise ValueError("minimum_scan_valid_fraction must be in (0, 1]")
        if self._minimum_depth_valid_points <= 0:
            raise ValueError("minimum_depth_valid_points must be positive")
        if not 0.0 < self._minimum_depth_valid_fraction <= 1.0:
            raise ValueError("minimum_depth_valid_fraction must be in (0, 1]")
        if not (
            math.isfinite(self._minimum_depth_range)
            and math.isfinite(self._maximum_depth_range)
            and 0.0 <= self._minimum_depth_range < self._maximum_depth_range
        ):
            raise ValueError("depth range must be finite, non-negative, and increasing")
        self._minimum_battery_voltage = float(self.get_parameter("minimum_battery_voltage").value)
        self._minimum_battery_percentage = float(self.get_parameter("minimum_battery_percentage").value)
        self._stow_tolerance = float(self.get_parameter("stow_tolerance").value)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._state_pub = self.create_publisher(String, "safety/supervisor_state", latched)
        self._base_pub = self.create_publisher(Bool, "safety/base_motion_permitted", latched)
        self._arm_pub = self.create_publisher(Bool, "safety/arm_motion_permitted", latched)
        self._stow_pub = self.create_publisher(Bool, "safety/arm_stowed", latched)
        self._test_mode_pub = self.create_publisher(Bool, "safety/test_mode", latched)
        self._diagnostics_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_subscription(String, "safety/driver_state", self._on_driver, latched)
        self.create_subscription(LaserScan, "/scan", self._on_scan, sensor_qos)
        self.create_subscription(PointCloud2, "/camera/depth/points", self._on_depth, sensor_qos)
        self.create_subscription(Odometry, "/odom", self._on_odometry, sensor_qos)
        self.create_subscription(Imu, "/imu/data", self._on_imu, sensor_qos)
        self.create_subscription(JointState, "/joint_states", self._on_joints, sensor_qos)
        self.create_subscription(
            Bool,
            str(self.get_parameter("arm_workspace_topic").value),
            self._on_arm_workspace,
            latched,
        )
        self.create_subscription(Bool, "safety/bumper_active", self._on_bumper, latched)
        self.create_subscription(Bool, "safety/estop_active", self._on_estop, latched)
        self.create_subscription(BatteryState, "/battery_state", self._on_battery, sensor_qos)
        self.create_subscription(
            DiagnosticArray, "/hardware/diagnostics", self._on_hardware_diagnostics, sensor_qos
        )
        self.create_service(Trigger, "safety/reset_fault", self._reset)

        frequency = float(self.get_parameter("publish_frequency").value)
        if not math.isfinite(frequency) or frequency <= 0.0:
            raise ValueError("publish_frequency must be finite and positive")
        if 1_000_000_000 / frequency >= permission_timeout:
            raise ValueError(
                "publish_frequency must refresh permission before permission_timeout"
            )
        self._watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / frequency, self._publish, clock=self._watchdog_clock)
        self._publish()

    def _now(self) -> int:
        return time.monotonic_ns()

    def _source_time_ns(self, stamp) -> int:
        source = stamp_ns(stamp)
        now = self._now()
        # Preserve capture age at receipt, then age it even if ROS time stops or jumps.
        return now - (self.get_clock().now().nanoseconds - source) if source else now

    def _on_driver(self, message: String) -> None:
        self._machine.driver_state = message.data
        healthy = message.data in {"DISARMED", "ARMED"}
        self._machine.update("driver", healthy, self._now(), message.data or "empty state")

    def _on_scan(self, message: LaserScan) -> None:
        coverage = max(
            0.0,
            abs(float(message.angle_increment)) * max(0, len(message.ranges) - 1)
            - self._scan_masked_angle,
        )
        stamp = stamp_ns(message.header.stamp)
        failure = None
        if not message.ranges:
            failure = "scan has no ranges"
        elif not math.isfinite(message.angle_increment) or message.angle_increment == 0.0:
            failure = "scan angle increment is invalid"
        elif (
            not math.isfinite(message.range_min)
            or not math.isfinite(message.range_max)
            or not 0.0 <= message.range_min < message.range_max
        ):
            failure = "scan range bounds are invalid"
        elif not _valid_scan_ranges(message, self._minimum_scan_valid_fraction):
            failure = "scan contains invalid ranges or too few valid returns"
        elif self._require_full_scan and coverage < self._minimum_scan_coverage:
            failure = (
                f"coverage={coverage:.2f} rad is below the "
                f"{self._minimum_scan_coverage:.2f} rad minimum"
            )
        elif stamp <= 0:
            failure = "scan timestamp is missing"
        self._machine.update(
            "scan", failure is None, self._source_time_ns(message.header.stamp),
            failure or f"coverage={coverage:.2f} rad",
        )

    def _on_depth(self, message: PointCloud2) -> None:
        stamp = stamp_ns(message.header.stamp)
        stream_healthy = _depth_layout(message) is not None and stamp > 0
        self._machine.update(
            "depth_stream", stream_healthy, self._source_time_ns(message.header.stamp),
            "malformed or stampless depth stream",
        )
        healthy = (
            _valid_depth_points(
                message,
                self._minimum_depth_valid_points,
                self._minimum_depth_valid_fraction,
                self._minimum_depth_range,
                self._maximum_depth_range,
            )
            and stamp > 0
        )
        if not healthy:
            self.get_logger().warning(
                f"invalid depth cloud ({message.width * message.height} points)",
                throttle_duration_sec=5.0,
            )
        self._machine.update(
            "depth", healthy, self._source_time_ns(message.header.stamp),
            "invalid, blind, or stampless point cloud",
        )

    def _on_odometry(self, message: Odometry) -> None:
        values = (
            message.pose.pose.position.x, message.pose.pose.position.y,
            message.pose.pose.orientation.z, message.pose.pose.orientation.w,
            message.twist.twist.linear.x, message.twist.twist.linear.y,
            message.twist.twist.angular.z,
        )
        healthy = all(math.isfinite(value) for value in values) and stamp_ns(message.header.stamp) > 0
        self._machine.update("odometry", healthy, self._source_time_ns(message.header.stamp), "non-finite/stampless odometry")

    def _on_imu(self, message: Imu) -> None:
        values = (
            message.angular_velocity.x, message.angular_velocity.y,
            message.angular_velocity.z,
            message.linear_acceleration.x, message.linear_acceleration.y,
            message.linear_acceleration.z,
        )
        healthy = all(math.isfinite(value) for value in values) and stamp_ns(message.header.stamp) > 0
        self._machine.update("imu", healthy, self._source_time_ns(message.header.stamp), "non-finite/stampless IMU feedback")

    def _on_joints(self, message: JointState) -> None:
        positions = dict(zip(message.name, message.position))
        healthy = (
            stamp_ns(message.header.stamp) > 0
            and all(name in positions and math.isfinite(positions[name]) for name in self._stow)
        )
        self._machine.arm_stowed = healthy and all(
            abs(positions[name] - expected) <= self._stow_tolerance
            for name, expected in self._stow.items()
        )
        self._machine.update("joints", healthy, self._source_time_ns(message.header.stamp), "incomplete/stampless joint feedback")

    def _on_bumper(self, message: Bool) -> None:
        self._machine.update("bumper", not message.data, self._now(), "bumper active")

    def _on_base_test(self, message: Bool) -> None:
        self._machine.update("base_test", bool(message.data), self._now(), "bounded test lease withdrawn")

    def _on_arm_workspace(self, message: Bool) -> None:
        self._machine.update(
            "arm_workspace", bool(message.data), self._now(),
            "MoveIt reports collision or workspace monitor is unhealthy",
        )

    def _on_estop(self, message: Bool) -> None:
        self._machine.update("estop", not message.data, self._now(), "E-stop active")

    def _on_battery(self, message: BatteryState) -> None:
        healthy = _valid_battery(
            message, self._minimum_battery_voltage, self._minimum_battery_percentage
        ) and stamp_ns(message.header.stamp) > 0
        self._machine.update("battery", healthy, self._source_time_ns(message.header.stamp), "battery below threshold or stampless")

    def _on_hardware_diagnostics(self, message: DiagnosticArray) -> None:
        healthy = stamp_ns(message.header.stamp) > 0 and bool(message.status) and all(
            status.level < DiagnosticStatus.ERROR for status in message.status
        )
        detail = "; ".join(
            f"{status.name}: {status.message}"
            for status in message.status if status.level >= DiagnosticStatus.ERROR
        ) or "no motor diagnostics"
        self._machine.update("motor_health", healthy, self._source_time_ns(message.header.stamp), detail)

    def _reset(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        response.success, response.message = self._machine.reset(self._now())
        self._publish()
        return response

    def _publish(self) -> None:
        ros_ns = self.get_clock().now().nanoseconds
        if ros_ns != self._last_ros_ns:
            progressing = ros_ns > 0 and (self._last_ros_ns is None or ros_ns > self._last_ros_ns)
            self._machine.update("clock", progressing, self._now(), "ROS clock stopped or moved backwards")
            self._last_ros_ns = ros_ns
        measured = self._machine.decision(self._now())
        decision = permit_unless_strict(
            measured, self._strict, self._machine.driver_state
        )
        if self._bounded_base_test:
            # The attended test also requires every measured arm input.
            decision.base_permitted = measured.base_permitted and measured.arm_permitted
        if self._last_arm_permitted is True and not decision.arm_permitted:
            self.get_logger().warn(
                f"Arm permission withdrawn: state={decision.state.value}; "
                f"faults={'; '.join(decision.faults) or 'none'}"
            )
        self._last_arm_permitted = decision.arm_permitted
        state = String()
        state.data = decision.state.value
        base = Bool()
        base.data = decision.base_permitted
        arm = Bool()
        arm.data = decision.arm_permitted
        self._state_pub.publish(state)
        self._base_pub.publish(base)
        self._arm_pub.publish(arm)
        self._stow_pub.publish(Bool(data=decision.arm_stowed))
        self._test_mode_pub.publish(Bool(data=self._qualification_mode))

        status = DiagnosticStatus()
        status.name = "lekiwi/safety_supervisor"
        status.hardware_id = "lekiwi"
        status.level = DiagnosticStatus.OK if not decision.faults else DiagnosticStatus.ERROR
        status.message = decision.state.value
        status.values = [
            KeyValue(key="base_motion_permitted", value=str(decision.base_permitted).lower()),
            KeyValue(key="arm_motion_permitted", value=str(decision.arm_permitted).lower()),
            KeyValue(key="arm_stowed", value=str(decision.arm_stowed).lower()),
            KeyValue(key="faults", value="; ".join(decision.faults)),
            KeyValue(key="latched_faults", value="; ".join(decision.latched_faults)),
            KeyValue(key="bounded_base_test", value=str(self._bounded_base_test).lower()),
            KeyValue(key="test_mode", value=str(self._qualification_mode).lower()),
        ]
        diagnostics = DiagnosticArray()
        diagnostics.header.stamp = self.get_clock().now().to_msg()
        diagnostics.status = [status]
        self._diagnostics_pub.publish(diagnostics)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[SafetySupervisor] = None
    try:
        node = SafetySupervisor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
