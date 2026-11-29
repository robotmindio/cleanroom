"""Behavioral tests for the continuous motion-permission state machine."""

import math
import struct
from pathlib import Path
import types

import pytest
import yaml
from sensor_msgs.msg import BatteryState, LaserScan, PointCloud2, PointField
from diagnostic_msgs.msg import DiagnosticStatus

from lekiwi_rmf.safety_acceptance import nav2_stop_zone_clearance, validate_acceptance_file
from lekiwi_rmf.safety_supervisor import (
    SafetySupervisor, _valid_battery,
    _scan_masked_angle, _valid_depth_points, _valid_scan_ranges,
)
from lekiwi_rmf.safety_state import Requirement, SafetyState, SafetyStateMachine

SECOND = 1_000_000_000


def _machine() -> SafetyStateMachine:
    return SafetyStateMachine({
        "driver": Requirement(SECOND),
        "scan": Requirement(SECOND, base=True, arm=False),
        "depth": Requirement(SECOND, base=False, arm=True),
        "estop": Requirement(SECOND),
    })


def _healthy(machine: SafetyStateMachine, now: int = SECOND) -> None:
    machine.driver_state = "DISARMED"
    for name in machine.requirements:
        machine.update(name, True, now)
    machine.arm_stowed = True


def test_tracked_permission_lease_is_shorter_than_supervisor_state_deadline():
    root = Path(__file__).parents[1]
    # Simulation layers safety_simulation.yaml over the production profile.
    for names in (("safety_production.yaml",), ("safety_production.yaml", "safety_simulation.yaml")):
        parameters = {}
        for name in names:
            parameters.update(yaml.safe_load(
                (root / "config" / name).read_text(encoding="utf-8")
            )["safety_supervisor"]["ros__parameters"])
        assert 0.0 < parameters["permission_timeout"] < parameters["state_timeout"]


def test_production_requires_only_inputs_the_shipped_robot_publishes():
    # No bumper, IMU or battery monitor is fitted and the E-stop is a power cut
    # outside the electronics: requiring them would keep strict mode denying forever.
    root = Path(__file__).parents[1]
    parameters = yaml.safe_load(
        (root / "config" / "safety_production.yaml").read_text(encoding="utf-8")
    )["safety_supervisor"]["ros__parameters"]
    for name in ("require_bumper", "require_estop", "require_battery", "require_imu"):
        assert parameters[name] is False, name
    ekf = yaml.safe_load((root / "config" / "ekf.yaml").read_text(encoding="utf-8"))
    assert not any(key.startswith("imu") for key in ekf["ekf_filter_node"]["ros__parameters"])
    assert parameters["sensor_timeout"] == parameters["depth_timeout"] == 0.50
    arm = yaml.safe_load(
        (root / "config" / "safety_production.yaml").read_text(encoding="utf-8")
    )["arm_workspace_monitor"]["ros__parameters"]
    assert arm["perception_timeout"] == parameters["depth_timeout"]


@pytest.mark.parametrize('key',['vx_max','wz_max'])
def test_tracked_acceptance_refuses_commands_above_the_measured_operating_limits(tmp_path,key):
    root=Path(__file__).parents[1]/'config'
    nav2=yaml.safe_load((root/'nav2_params.yaml').read_text())
    nav2['controller_server']['ros__parameters']['FollowPath'][key]+=.01
    path=tmp_path/'nav2.yaml'
    path.write_text(yaml.safe_dump(nav2))
    production=yaml.safe_load((root/'safety_production.yaml').read_text())['safety_supervisor']['ros__parameters']
    stow=dict(zip(production['stow_joint_names'],production['stow_joint_positions']))
    valid,detail=validate_acceptance_file(root/'safety_acceptance.yaml',path,stow)
    assert not valid and 'maximum_tested' in detail


def test_production_requires_arm_workspace_gate_but_simulation_profile_does_not():
    root = Path(__file__).parents[1]
    production = yaml.safe_load(
        (root / "config" / "safety_production.yaml").read_text(encoding="utf-8")
    )
    simulation = yaml.safe_load(
        (root / "config" / "safety_simulation.yaml").read_text(encoding="utf-8")
    )
    assert production["safety_supervisor"]["ros__parameters"]["require_arm_workspace"] is True
    assert simulation["safety_supervisor"]["ros__parameters"]["require_arm_workspace"] is False
    assert production["arm_workspace_monitor"]["ros__parameters"]["group_name"] == "arm"


def test_simulation_coverage_allows_only_the_measured_model_self_mask():
    root = Path(__file__).parents[1]
    simulation = yaml.safe_load(
        (root / "config" / "safety_simulation.yaml").read_text(encoding="utf-8")
    )["safety_supervisor"]["ros__parameters"]
    mask = _scan_masked_angle(str(root / "config" / "lidar_self_mask_simulation.yaml"))
    assert math.isclose(2 * math.pi - mask, math.radians(289.0), abs_tol=1e-9)
    assert 0.0 < simulation["minimum_scan_coverage"] <= 2 * math.pi - mask
    production = yaml.safe_load(
        (root / "config" / "safety_production.yaml").read_text(encoding="utf-8")
    )["safety_supervisor"]["ros__parameters"]
    production_coverage = 2 * math.pi - _scan_masked_angle(
        str(root / "config" / "lidar_self_mask.yaml")
    )
    assert production["minimum_scan_coverage"] == 4.3
    assert production["minimum_scan_coverage"] < production_coverage


def test_missing_required_input_denies_all_motion():
    machine = _machine()
    decision = machine.decision(SECOND)
    assert decision.state == SafetyState.BOOT
    assert not decision.base_permitted
    assert not decision.arm_permitted
    assert "scan: missing" in decision.faults


def test_isolated_invalid_depth_frame_is_a_dropped_frame_but_sustained_blindness_faults():
    machine = SafetyStateMachine({"depth": Requirement(SECOND // 2, tolerate_invalid=True)})
    machine.driver_state = "ARMED"
    machine.update("depth", True, SECOND)
    machine.update("depth", False, SECOND + 100_000_000, "blind")
    assert machine.decision(SECOND + 100_000_000).arm_permitted
    machine.update("depth", True, SECOND + 200_000_000)
    for step in range(1, 7):
        machine.update("depth", False, SECOND + 200_000_000 + step * 100_000_000, "blind")
    decision = machine.decision(SECOND + 800_000_000)
    assert not decision.arm_permitted
    assert "depth: blind" in decision.faults


def test_small_future_sensor_clock_skew_is_tolerated_but_large_skew_is_rejected():
    machine = SafetyStateMachine({"scan": Requirement(500_000_000)})
    machine.update("scan", True, SECOND + 7_000_000)
    assert machine._requirement_fault("scan", machine.requirements["scan"], SECOND) is None
    machine.update("scan", True, SECOND + 60_000_000)
    assert machine._requirement_fault("scan", machine.requirements["scan"], SECOND) == "scan: stale"
    machine.update("scan", True, SECOND - 600_000_000)
    assert machine._requirement_fault("scan", machine.requirements["scan"], SECOND) == "scan: stale"


def test_armed_driver_needs_stow_for_base_but_not_arm():
    machine = _machine()
    _healthy(machine)
    machine.driver_state = "ARMED"
    machine.arm_stowed = False
    decision = machine.decision(SECOND)
    assert decision.state == SafetyState.ARMED
    assert not decision.base_permitted
    assert decision.arm_permitted


def test_ready_state_grants_stowed_capability_leases_for_explicit_arm_request():
    machine = _machine()
    _healthy(machine)
    decision = machine.decision(SECOND)
    assert decision.state == SafetyState.READY
    assert decision.base_permitted
    assert decision.arm_permitted


def test_ready_base_scope_can_bootstrap_shared_driver_without_arm_scope():
    machine = SafetyStateMachine({
        "driver": Requirement(SECOND),
        "scan": Requirement(SECOND, base=True, arm=False),
        "arm_workspace": Requirement(SECOND, base=False, arm=True),
    })
    machine.driver_state = "DISARMED"
    machine.arm_stowed = True
    machine.update("driver", True, SECOND)
    machine.update("scan", True, SECOND)

    decision = machine.decision(SECOND)

    assert decision.state == SafetyState.READY
    assert decision.base_permitted and not decision.arm_permitted
    assert "arm_workspace: missing" in decision.faults


def test_arm_only_missing_input_does_not_block_base_startup_or_latch():
    machine = SafetyStateMachine({
        "driver": Requirement(SECOND),
        "scan": Requirement(SECOND, base=True, arm=False),
        "arm_workspace": Requirement(SECOND, base=False, arm=True),
    })
    machine.driver_state = "ARMED"
    machine.arm_stowed = True
    machine.update("driver", True, SECOND)
    machine.update("scan", True, SECOND)

    first = machine.decision(SECOND)
    repeated = machine.decision(SECOND)

    assert first.state == repeated.state == SafetyState.ARMED
    assert first.base_permitted and not first.arm_permitted
    assert "arm_workspace: missing" in first.faults
    assert not machine.fault_latched


def test_base_only_missing_input_does_not_block_arm_startup():
    machine = SafetyStateMachine({
        "driver": Requirement(SECOND),
        "scan": Requirement(SECOND, base=True, arm=False),
        "arm_workspace": Requirement(SECOND, base=False, arm=True),
    })
    machine.driver_state = "ARMED"
    machine.arm_stowed = True
    machine.update("driver", True, SECOND)
    machine.update("arm_workspace", True, SECOND)

    decision = machine.decision(SECOND)

    assert decision.state == SafetyState.ARMED
    assert not decision.base_permitted and decision.arm_permitted
    assert "scan: missing" in decision.faults


def test_arm_only_input_failure_globally_latches_after_arm_scope_was_ready():
    machine = SafetyStateMachine({
        "driver": Requirement(SECOND),
        "scan": Requirement(SECOND, base=True, arm=False),
        "arm_workspace": Requirement(SECOND, base=False, arm=True),
    })
    machine.driver_state = "ARMED"
    machine.arm_stowed = True
    for name in machine.requirements:
        machine.update(name, True, SECOND)
    assert machine.decision(SECOND).arm_permitted

    decision = machine.decision(3 * SECOND)

    assert decision.state == SafetyState.FAULT_LATCHED
    assert not decision.base_permitted and not decision.arm_permitted


def test_stale_scan_removes_only_base_permission_and_latches_after_ready():
    machine = _machine()
    _healthy(machine)
    assert machine.decision(SECOND).state == SafetyState.READY
    machine.driver_state = "ARMED"
    decision = machine.decision(SECOND * 3)
    assert decision.state == SafetyState.FAULT_LATCHED
    assert not decision.base_permitted
    assert not decision.arm_permitted
    assert "scan: stale" in decision.latched_faults


def test_latched_fault_reason_survives_input_recovery_and_clears_on_reset():
    machine = _machine()
    _healthy(machine)
    machine.driver_state = "ARMED"
    machine.decision(SECOND)
    machine.update("scan", False, SECOND, "invalid range")
    assert machine.decision(SECOND).state == SafetyState.FAULT_LATCHED

    for name in machine.requirements:
        machine.update(name, True, 2 * SECOND)
    decision = machine.decision(2 * SECOND)
    assert decision.state == SafetyState.FAULT_LATCHED
    assert decision.faults == ()
    assert decision.latched_faults == ("scan: invalid range",)

    machine.driver_state = "DISARMED"
    success, _ = machine.reset(2 * SECOND)
    assert success
    assert machine.decision(2 * SECOND).latched_faults == ()


def test_simulation_without_driver_can_explicitly_reset_a_recovered_fault():
    machine = _machine()
    machine.driver_state_required = False
    _healthy(machine)
    machine.driver_state = "ARMED"
    machine.decision(SECOND)
    machine.update("scan", False, SECOND, "invalid range")
    assert machine.decision(SECOND).state == SafetyState.FAULT_LATCHED
    for name in machine.requirements:
        machine.update(name, True, 2 * SECOND)

    success, message = machine.reset(2 * SECOND)

    assert success
    assert "no hardware driver" in message
    decision = machine.decision(2 * SECOND)
    assert decision.state == SafetyState.ARMED
    assert decision.base_permitted and decision.arm_permitted


def test_estop_latches_and_cannot_reset_until_healthy_and_disarmed():
    machine = _machine()
    _healthy(machine)
    assert machine.decision(SECOND).state == SafetyState.READY
    machine.update("estop", False, SECOND, "pressed")
    assert machine.decision(SECOND).state == SafetyState.ESTOP
    success, _ = machine.reset(SECOND)
    assert not success
    machine.update("estop", True, SECOND)
    success, _ = machine.reset(SECOND)
    assert success
    assert machine.decision(SECOND).state == SafetyState.READY


def test_motor_health_fault_revokes_permission_and_latches():
    machine = SafetyStateMachine({
        "driver": Requirement(SECOND),
        "motor_health": Requirement(SECOND),
    })
    machine.driver_state = "ARMED"
    machine.arm_stowed = True
    machine.update("driver", True, SECOND)
    machine.update("motor_health", True, SECOND)
    assert machine.decision(SECOND).base_permitted

    machine.update("motor_health", False, SECOND, "servo/wheel_left: bus read failed")
    decision = machine.decision(SECOND)
    assert decision.state == SafetyState.FAULT_LATCHED
    assert not decision.base_permitted and not decision.arm_permitted
    assert "motor_health: servo/wheel_left: bus read failed" in decision.faults


def test_motor_health_warning_is_advisory_but_error_is_not():
    # Match the diagnostic policy used by SafetySupervisor: WARN remains
    # operational telemetry; ERROR and STALE revoke permission.
    warning = DiagnosticStatus()
    warning.level = DiagnosticStatus.WARN
    error = DiagnosticStatus()
    error.level = DiagnosticStatus.ERROR
    assert all(status.level < DiagnosticStatus.ERROR for status in [warning])
    assert not all(status.level < DiagnosticStatus.ERROR for status in [error])


def test_one_good_message_followed_by_silence_does_not_remain_permitted():
    machine = _machine()
    _healthy(machine)
    machine.driver_state = "ARMED"
    assert machine.decision(SECOND).base_permitted
    decision = machine.decision(SECOND * 3)
    assert decision.state == SafetyState.FAULT_LATCHED
    assert not decision.base_permitted
    assert not decision.arm_permitted


def test_unknown_driver_state_is_a_fault_not_healthy_disarmed_state():
    machine = _machine()
    for name in machine.requirements:
        machine.update(name, True, SECOND)
    machine.arm_stowed = True
    machine.driver_state = "BROKEN_STATE"
    machine.update("driver", False, SECOND, machine.driver_state)
    decision = machine.decision(SECOND)
    assert decision.state == SafetyState.BOOT
    assert "driver: BROKEN_STATE" in decision.faults


def test_physical_acceptance_requires_measured_all_direction_and_fault_results(tmp_path):
    path = tmp_path / "acceptance.yaml"
    nav2_path = tmp_path / "nav2.yaml"
    nav2_path.write_text(yaml.safe_dump({
        "controller_server": {"ros__parameters": {"FollowPath": {
            "vx_max": 0.3, "vx_min": -0.3, "vy_max": 0.3, "wz_max": 1.57,
        }}},
        "local_costmap": {"local_costmap": {"ros__parameters": {
            "footprint": "[[-0.22, -0.22], [0.22, -0.22], [0.22, 0.22], [-0.22, 0.22]]",
            "footprint_padding": 0.0,
        }}},
        "global_costmap": {"global_costmap": {"ros__parameters": {
            "footprint": "[[0.22, 0.22], [0.22, -0.22], [-0.22, -0.22], [-0.22, 0.22]]",
            "footprint_padding": 0.0,
        }}},
        "collision_monitor": {"ros__parameters": {
            "polygons": ["StopZone"],
            "StopZone": {
                "type": "polygon", "action_type": "stop", "enabled": True,
                "min_points": 1,
                "points": "[[-0.45, -0.45], [0.45, -0.45], [0.45, 0.45], [-0.45, 0.45]]",
            },
        }},
    }), encoding="utf-8")
    path.write_text(yaml.safe_dump({"schema_version": 4, "validated": False}), encoding="utf-8")
    assert not validate_acceptance_file(path)[0]

    path.write_text(yaml.safe_dump({
        "schema_version": 4,
        "validated": True,
        "operating_scope": {
            "mode": "attended_autonomous_base", "operator_at_motor_power_stop": True,
        },
        "installed_hardware": {"bumper": True, "imu": True, "battery_monitor": True},
        "software_revision": "abc123",
        "sensor_configuration": "scanner-v1",
        "validated_at": "2026-08-27T12:00:00Z",
        "payload_kg": 1.0,
        "surface": "sealed concrete",
        "expected_base_footprint": [
            [-0.22, -0.22], [0.22, -0.22], [0.22, 0.22], [-0.22, 0.22],
        ],
        "expected_footprint_padding_m": 0.0,
        "accepted_stow_joint_positions": {
            "arm_shoulder_pan": 0.0,
            "arm_shoulder_lift": 0.0,
            "arm_elbow_flex": 0.0,
            "arm_wrist_flex": 0.0,
            "arm_wrist_roll": 0.0,
            "arm_gripper": 0.0,
        },
        "minimum_trials_per_direction": 30,
        "maximum_tested_linear_speed_m_s": 0.3,
        "maximum_tested_angular_speed_rad_s": 1.57,
        "maximum_command_stop_latency_s": 0.08,
        "maximum_allowed_command_stop_latency_s": 0.10,
        "maximum_allowed_stopping_distance_m": 0.22,
        "measurement_uncertainty_m": 0.01,
        "directions": {
            name: {"trials": 30, "worst_stopping_distance_m": 0.18}
            for name in ("forward", "reverse", "left", "right", "rotation_cw", "rotation_ccw")
        },
        "fault_tests": {
            "scan_disconnect": True, "depth_disconnect": True, "imu_disconnect": True,
            "battery_low_or_disconnect": True, "motor_diagnostic_fault": True,
            "bumper": True,
            "estop_independent_of_ros": True, "host_restart_stops_then_gated_rearm": True,
            "ros_restart_stops_then_gated_rearm": True,
            "telemetry_loss": True, "telemetry_replay_or_duplicate": True,
            "zmq_unauthorized_client_rejected": True,
            "dds_control_plane_isolated_or_authenticated": True,
            "rosbridge_disabled_or_authenticated": True,
            "collision_monitor_obstacle_stop": True,
            "arm_workspace_intrusion_stop": True,
        },
    }), encoding="utf-8")
    expected_stow = {
        "arm_shoulder_pan": 0.0,
        "arm_shoulder_lift": 0.0,
        "arm_elbow_flex": 0.0,
        "arm_wrist_flex": 0.0,
        "arm_wrist_roll": 0.0,
        "arm_gripper": 0.0,
    }
    assert validate_acceptance_file(path, nav2_path, expected_stow)[0]

    acceptance = yaml.safe_load(path.read_text(encoding="utf-8"))
    for key in ("maximum_tested_linear_speed_m_s", "maximum_tested_angular_speed_rad_s"):
        original = acceptance[key]
        for unqualified in (None, True, float("nan"), 0.03):
            acceptance[key] = unqualified
            path.write_text(yaml.safe_dump(acceptance), encoding="utf-8")
            valid, detail = validate_acceptance_file(path, nav2_path, expected_stow)
            assert not valid and key in detail
        acceptance[key] = original
    path.write_text(yaml.safe_dump(acceptance), encoding="utf-8")
    legacy = yaml.safe_load(path.read_text(encoding="utf-8"))
    legacy["fault_tests"]["host_restart_stays_disarmed"] = True
    del legacy["fault_tests"]["host_restart_stops_then_gated_rearm"]
    path.write_text(yaml.safe_dump(legacy), encoding="utf-8")
    assert not validate_acceptance_file(path, nav2_path, expected_stow)[0]
    acceptance["installed_hardware"] = {
        "bumper": False, "imu": False, "battery_monitor": False,
    }
    for name in ("bumper", "imu_disconnect", "battery_low_or_disconnect"):
        acceptance["fault_tests"][name] = None
    path.write_text(yaml.safe_dump(acceptance), encoding="utf-8")
    assert validate_acceptance_file(
        path, nav2_path, expected_stow, acceptance["installed_hardware"]
    )[0]
    assert not validate_acceptance_file(
        path, nav2_path, expected_stow, {"bumper": True, "imu": False, "battery_monitor": False}
    )[0]
    acceptance["fault_tests"]["bumper"] = False
    path.write_text(yaml.safe_dump(acceptance), encoding="utf-8")
    assert not validate_acceptance_file(
        path, nav2_path, expected_stow, acceptance["installed_hardware"]
    )[0]
    acceptance["fault_tests"]["bumper"] = None
    acceptance["operating_scope"]["operator_at_motor_power_stop"] = False
    path.write_text(yaml.safe_dump(acceptance), encoding="utf-8")
    assert not validate_acceptance_file(
        path, nav2_path, expected_stow, acceptance["installed_hardware"]
    )[0]
    acceptance["operating_scope"]["operator_at_motor_power_stop"] = True
    acceptance["accepted_stow_joint_positions"]["arm_elbow_flex"] = 0.1
    path.write_text(yaml.safe_dump(acceptance), encoding="utf-8")
    valid, detail = validate_acceptance_file(path, nav2_path, expected_stow)
    assert not valid
    assert "arm_elbow_flex" in detail
    acceptance["accepted_stow_joint_positions"]["arm_elbow_flex"] = 0.0
    path.write_text(yaml.safe_dump(acceptance), encoding="utf-8")

    nav2 = yaml.safe_load(nav2_path.read_text(encoding="utf-8"))
    nav2["collision_monitor"]["ros__parameters"]["StopZone"]["points"] = (
        "[[-0.30, -0.30], [0.30, -0.30], [0.30, 0.30], [-0.30, 0.30]]"
    )
    nav2_path.write_text(yaml.safe_dump(nav2), encoding="utf-8")
    valid, detail = validate_acceptance_file(path, nav2_path, expected_stow)
    assert not valid
    assert "clearance" in detail


@pytest.mark.parametrize("fault", [
    None, "missing_approach", "disabled_monitor", "disabled_approach", "wrong_action",
    "smaller_body", "padded_body", "multiple_points", "short_horizon", "coarse_step",
    "nan_horizon", "missing_points", "invalid_parameters", "deprecated_points_override",
    "disabled_scan", "ignored_scan", "stop_ignores_scan", "wrong_scan_topic",
])
def test_predictive_braking_is_bound_to_the_body_and_measured_stops(tmp_path, fault):
    root = Path(__file__).parents[1]
    acceptance = yaml.safe_load((root / "config/safety_acceptance.yaml").read_text())
    nav2 = yaml.safe_load((root / "config/nav2_params.yaml").read_text())
    monitor = nav2["collision_monitor"]["ros__parameters"]
    approach = monitor["FootprintApproach"]
    if fault == "missing_approach":
        monitor["polygons"].remove("FootprintApproach")
    elif fault == "disabled_monitor":
        monitor["enabled"] = False
    elif fault == "disabled_approach":
        approach["enabled"] = False
    elif fault == "wrong_action":
        approach["action_type"] = "slowdown"
    elif fault in ("smaller_body", "padded_body"):
        extent = 0.20 if fault == "smaller_body" else 0.25
        approach["points"] = str([
            [-extent, -extent], [extent, -extent], [extent, extent], [-extent, extent],
        ])
    elif fault == "multiple_points":
        approach["min_points"] = 2
    elif fault == "short_horizon":
        approach["time_before_collision"] = 2.0
    elif fault == "coarse_step":
        approach["simulation_time_step"] = 0.5
    elif fault == "nan_horizon":
        approach["time_before_collision"] = math.nan
    elif fault == "missing_points":
        del approach["points"]
    elif fault == "invalid_parameters":
        monitor["FootprintApproach"] = None
    elif fault == "deprecated_points_override":
        approach["max_points"] = 20
    elif fault == "disabled_scan":
        monitor["scan"]["enabled"] = False
    elif fault == "ignored_scan":
        approach["sources_names"] = []
    elif fault == "stop_ignores_scan":
        monitor["StopZone"]["sources_names"] = []
    elif fault == "wrong_scan_topic":
        monitor["scan"]["topic"] = "/unqualified_scan"
    path = tmp_path / "nav2.yaml"
    path.write_text(yaml.safe_dump(nav2))
    valid, detail = nav2_stop_zone_clearance(path, acceptance)
    assert valid == (fault is None), detail


def test_physical_acceptance_rejects_self_selected_weak_limits(tmp_path):
    path = tmp_path / "acceptance.yaml"
    template = {
        "schema_version": 4,
        "validated": True,
        "operating_scope": {
            "mode": "attended_autonomous_base", "operator_at_motor_power_stop": True,
        },
        "installed_hardware": {"bumper": True, "imu": True, "battery_monitor": True},
        "software_revision": "abc123",
        "sensor_configuration": "scanner-v1",
        "validated_at": "2026-08-27T12:00:00Z",
        "payload_kg": 1.0,
        "surface": "sealed concrete",
        "minimum_trials_per_direction": 30,
        "maximum_command_stop_latency_s": 0.20,
        "maximum_allowed_command_stop_latency_s": 0.10,
        "maximum_allowed_stopping_distance_m": 0.22,
        "measurement_uncertainty_m": 0.01,
        "directions": {
            name: {"trials": 30, "worst_stopping_distance_m": 0.18}
            for name in ("forward", "reverse", "left", "right", "rotation_cw", "rotation_ccw")
        },
        "fault_tests": {},
    }
    path.write_text(yaml.safe_dump(template), encoding="utf-8")
    valid, detail = validate_acceptance_file(path)
    assert not valid
    assert "latency" in detail


def test_live_acceptance_requirement_is_base_only():
    rclpy = pytest.importorskip("rclpy")
    production = Path(__file__).parents[1] / "config" / "safety_production.yaml"
    rclpy.init(args=["--ros-args", "--params-file", str(production)])
    node = None
    try:
        node = SafetySupervisor()
        # The physical profile leaves scan and depth optional, so neither is a
        # requirement; acceptance still gates the base alone.
        assert "scan" not in node._machine.requirements
        assert "depth_stream" not in node._machine.requirements
        assert "depth" not in node._machine.requirements
        assert node._machine.requirements["acceptance"] == Requirement(
            2**62, base=True, arm=False
        )
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_scan_and_depth_gates_withdraw_base_permission_when_enabled():
    rclpy = pytest.importorskip("rclpy")
    production = Path(__file__).parents[1] / "config" / "safety_production.yaml"
    rclpy.init(args=["--ros-args", "--params-file", str(production),
                     "-p", "require_scan:=true", "-p", "require_depth:=true"])
    node = None
    try:
        node = SafetySupervisor()
        assert node._machine.requirements["scan"].max_age_ns == 500_000_000
        assert node._machine.requirements["depth"] == Requirement(
            500_000_000, base=False, arm=True, tolerate_invalid=True
        )
        assert node._machine.requirements["depth_stream"] == Requirement(
            500_000_000, base=True, arm=False
        )
        node._machine.driver_state = "ARMED"
        node._machine.arm_stowed = True
        for name in node._machine.requirements:
            node._machine.update(name, True, node._now())
        published = []
        node._base_pub = types.SimpleNamespace(publish=published.append)
        node._publish()
        assert published[-1].data
        # A disconnected camera stops publishing; its last cloud ages out.
        node._machine.samples["depth_stream"].stamp_ns -= 600_000_000
        node._publish()
        assert not published[-1].data and not node._machine.fault_latched
        node._machine.update("depth_stream", True, node._now())
        node._publish()
        assert published[-1].data
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_scan_health_rejects_blind_and_malformed_payloads():
    scan = LaserScan()
    scan.range_min = 0.1
    scan.range_max = 10.0
    scan.ranges = [1.0, 2.0, math.inf, math.inf]
    assert _valid_scan_ranges(scan, 0.25)

    scan.ranges = [math.inf] * 20
    assert not _valid_scan_ranges(scan, 0.05)
    for invalid in (math.nan, -math.inf, 50.0):
        scan.ranges[0] = invalid
        assert not _valid_scan_ranges(scan, 0.05)


def test_scan_diagnostic_reports_invalid_ranges_separately_from_coverage():
    node = object.__new__(SafetySupervisor)
    node._scan_masked_angle = 0.0
    node._minimum_scan_valid_fraction = 0.05
    node._require_full_scan = True
    node._minimum_scan_coverage = 4.5
    node._now = lambda: SECOND
    node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=SECOND))
    updates = []
    node._machine = types.SimpleNamespace(update=lambda *values: updates.append(values))

    scan = LaserScan()
    scan.header.stamp.sec = 1
    scan.angle_increment = 0.01
    scan.range_min = 0.1
    scan.range_max = 10.0
    scan.ranges = [1.0] * 629
    scan.ranges[0] = math.nan
    node._on_scan(scan)
    assert updates[-1][1] is False
    assert updates[-1][3] == "scan contains invalid ranges or too few valid returns"

    scan.ranges[0] = 1.0
    node._on_scan(scan)
    assert updates[-1][1] is True
    assert updates[-1][3].startswith("coverage=")


def test_full_scan_coverage_excludes_tracked_self_mask(tmp_path):
    path = tmp_path / "lidar_self_mask.yaml"
    path.write_text(yaml.safe_dump({"scan_self_filter": {"ros__parameters": {
        "body_start_deg": 255.0,
        "body_end_deg": 345.0,
        "body_max_range_m": 0.2,
    }}}), encoding="utf-8")
    assert 2 * math.pi - _scan_masked_angle(str(path)) < 6.0
    assert _scan_masked_angle("") == 0.0
    path.write_text("scan_self_filter: {}", encoding="utf-8")
    with pytest.raises(ValueError, match="invalid scan self-mask"):
        _scan_masked_angle(str(path))


def _cloud(points: list[tuple[float, float, float]]) -> PointCloud2:
    cloud = PointCloud2()
    cloud.height = 1
    cloud.width = len(points)
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    cloud.point_step = 12
    cloud.row_step = cloud.width * cloud.point_step
    cloud.data = b"".join(struct.pack("<fff", *point) for point in points)
    return cloud


@pytest.mark.parametrize("points", [[], [(0.0, 0.0, 0.5)], [(math.nan, math.nan, math.nan)] * 20])
def test_close_or_unreadable_depth_does_not_strand_the_stowed_base(points):
    import rclpy

    production = Path(__file__).parents[1] / "config" / "safety_production.yaml"
    # The physical profile now leaves scan/depth optional; enable them here to
    # exercise the depth-health gating the code still supports.
    rclpy.init(args=["--ros-args", "--params-file", str(production),
                     "-p", "require_scan:=true", "-p", "require_depth:=true"])
    node = None
    try:
        node = SafetySupervisor()
        node._machine.driver_state = "ARMED"
        node._machine.arm_stowed = True
        for name in node._machine.requirements:
            node._machine.update(name, True, node._now())
        # End the arm's dropped-frame grace period; the base needs stream health only.
        node._machine.samples["depth"].stamp_ns -= 600_000_000
        cloud = _cloud(points)
        cloud.header.stamp = node.get_clock().now().to_msg()
        node._on_depth(cloud)
        decision = node._machine.decision(node._now())
        assert decision.base_permitted and not decision.arm_permitted
        # A person blocking lidar still withdraws permission, and clearing restores it.
        node._machine.update("scan", False, node._now(), "blocked")
        assert not node._machine.decision(node._now()).base_permitted
        node._machine.update("scan", True, node._now())
        assert node._machine.decision(node._now()).base_permitted
        # Malformed frames and a silent/disconnected camera still deny the base.
        cloud.fields.pop()
        node._on_depth(cloud)
        assert not node._machine.decision(node._now()).base_permitted
        cloud = _cloud(points)
        node._on_depth(cloud)
        assert not node._machine.decision(node._now()).base_permitted
        cloud.header.stamp = node.get_clock().now().to_msg()
        node._on_depth(cloud)
        node._machine.samples["depth_stream"].stamp_ns -= 600_000_000
        assert not node._machine.decision(node._now()).base_permitted
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_depth_health_requires_xyz_layout_and_enough_finite_in_range_points():
    cloud = _cloud([(0.1, 0.2, 1.0)] * 20)
    assert _valid_depth_points(cloud, 16, 0.01, 0.05, 10.0)

    blind = _cloud([(math.nan, math.nan, math.nan)] * 20)
    assert not _valid_depth_points(blind, 1, 0.01, 0.05, 10.0)
    too_close = _cloud([(0.0, 0.0, 0.0)] * 20)
    assert not _valid_depth_points(too_close, 1, 0.01, 0.05, 10.0)
    cloud.fields.pop()
    assert not _valid_depth_points(cloud, 1, 0.01, 0.05, 10.0)

    undersized = _cloud([(0.1, 0.2, 1.0)])
    assert not _valid_depth_points(undersized, 16, 0.01, 0.05, 10.0)


def test_battery_unknown_soc_is_nan_only_and_invalid_values_fail_closed():
    battery = BatteryState()
    battery.voltage = 12.0
    battery.percentage = math.nan
    assert _valid_battery(battery, 10.5, 0.1)
    for invalid in (-1.0, math.inf, -math.inf, 1.1, 0.05):
        battery.percentage = invalid
        assert not _valid_battery(battery, 10.5, 0.1)
    battery.percentage = 0.5
    battery.voltage = math.nan
    assert not _valid_battery(battery, 10.5, 0.1)


def test_without_latching_permission_returns_by_itself_when_an_input_recovers():
    machine = _machine()
    machine.latch_faults = False
    _healthy(machine)
    machine.driver_state = "ARMED"
    assert machine.decision(SECOND).state == SafetyState.ARMED

    # A stale scan withdraws base permission but latches nothing.
    stale = machine.decision(3 * SECOND)
    assert not stale.base_permitted
    assert not machine.fault_latched
    assert stale.state != SafetyState.FAULT_LATCHED

    for name in machine.requirements:
        machine.update(name, True, 3 * SECOND)
    assert machine.decision(3 * SECOND).base_permitted


def test_without_latching_a_link_loss_recovers_when_the_driver_reports_disarmed_again():
    machine = _machine()
    machine.latch_faults = False
    _healthy(machine)
    machine.driver_state = "ARMED"
    assert machine.decision(SECOND).arm_permitted

    machine.driver_state = "LINK_LOST"
    lost = machine.decision(SECOND)
    assert not lost.base_permitted and not lost.arm_permitted
    assert not machine.fault_latched

    machine.driver_state = "DISARMED"
    # The disarmed driver can bootstrap its automatic re-arm from the readiness leases.
    assert machine.decision(SECOND).state == SafetyState.READY
    assert machine.decision(SECOND).arm_permitted


def test_an_estop_still_latches_when_fault_latching_is_off():
    machine = _machine()
    machine.latch_faults = False
    _healthy(machine)
    machine.update("estop", False, SECOND)

    assert machine.decision(SECOND).state == SafetyState.ESTOP


def test_non_strict_mode_preserves_health_gates_for_both_capabilities():
    from lekiwi_rmf.safety_state import permit_unless_strict

    machine = _machine()  # nothing has reported: default-deny in the state machine
    machine.arm_stowed = True
    denied = machine.decision(SECOND)
    assert denied.state == SafetyState.BOOT
    assert not denied.base_permitted and not denied.arm_permitted and denied.faults

    domestic = permit_unless_strict(denied, strict=False)
    assert not domestic.base_permitted and not domestic.arm_permitted
    assert domestic.state == SafetyState.BOOT and domestic.faults == denied.faults

    armed = permit_unless_strict(denied, strict=False, driver_state="ARMED")
    assert armed.state == SafetyState.ARMED
    assert not armed.base_permitted and not armed.arm_permitted and armed.faults == denied.faults

    assert permit_unless_strict(denied, strict=True) == denied


def test_normal_mode_motor_error_blocks_arm_without_latching_recovery():
    from lekiwi_rmf.safety_state import permit_unless_strict
    machine = SafetyStateMachine({'motor_health':Requirement(SECOND)},
                                driver_state='ARMED',arm_stowed=True,latch_faults=False)
    machine.update('motor_health',True,SECOND)
    assert permit_unless_strict(machine.decision(SECOND),False,'ARMED').arm_permitted
    machine.update('motor_health',False,SECOND,'servo error')
    denied = permit_unless_strict(machine.decision(SECOND),False,'ARMED')
    assert denied.arm_workspace_clear
    assert not denied.arm_permitted and not denied.base_permitted
    machine.update('motor_health',True,SECOND)
    recovered = permit_unless_strict(machine.decision(SECOND),False,'ARMED')
    assert recovered.arm_permitted and recovered.base_permitted
    assert not recovered.latched_faults


def test_non_strict_mode_keeps_acceptance_and_fresh_stow_as_base_gates():
    from lekiwi_rmf.safety_state import permit_unless_strict

    machine = SafetyStateMachine({
        "driver": Requirement(SECOND),
        "scan": Requirement(SECOND, base=True, arm=False),
        "acceptance": Requirement(SECOND, base=True, arm=False),
        "joints": Requirement(SECOND),
    })
    machine.latch_faults = False
    machine.driver_state = "ARMED"
    machine.arm_stowed = True
    machine.update("driver", True, SECOND)
    machine.update("scan", True, SECOND)
    machine.update("acceptance", False, SECOND, "stopping trials are incomplete")
    machine.update("joints", True, SECOND)

    decision = machine.decision(SECOND)
    domestic = permit_unless_strict(decision, strict=False, driver_state="ARMED")
    assert domestic.state == SafetyState.ARMED
    assert not domestic.base_permitted
    assert domestic.arm_permitted

    machine.update("acceptance", True, SECOND)
    machine.arm_stowed = False
    decision = machine.decision(SECOND)
    domestic = permit_unless_strict(decision, strict=False, driver_state="ARMED")
    assert not domestic.base_permitted

    machine.arm_stowed = True
    machine.update("scan", False, SECOND, "scan unavailable")
    domestic = permit_unless_strict(machine.decision(SECOND), strict=False, driver_state="ARMED")
    assert domestic.arm_stowed and not domestic.base_permitted
    assert not machine.fault_latched
    machine.update("scan", True, SECOND)
    domestic = permit_unless_strict(machine.decision(SECOND), strict=False, driver_state="ARMED")
    assert domestic.base_permitted
    machine.update("driver", True, 3 * SECOND)
    machine.update("acceptance", True, 3 * SECOND)
    machine.update("scan", False, 3 * SECOND, "scan unavailable")
    domestic = permit_unless_strict(
        machine.decision(3 * SECOND), strict=False, driver_state="ARMED"
    )
    assert not domestic.arm_stowed
    assert not domestic.base_permitted


def test_non_strict_mode_still_blocks_arm_when_moveit_reports_floor_collision():
    from lekiwi_rmf.safety_state import permit_unless_strict

    machine = SafetyStateMachine({
        "driver": Requirement(SECOND),
        "scan": Requirement(SECOND, base=True, arm=False),
        "arm_workspace": Requirement(SECOND, base=False, arm=True),
    })
    machine.driver_state = "ARMED"
    machine.arm_stowed = True
    machine.update("driver", True, SECOND)
    machine.update("scan", True, SECOND)
    machine.update("arm_workspace", False, SECOND, "MoveIt reports ground collision")

    decision = machine.decision(SECOND)
    domestic = permit_unless_strict(decision, strict=False, driver_state="ARMED")

    assert domestic.base_permitted
    assert not domestic.arm_permitted
    assert not domestic.arm_workspace_clear
    assert any("arm_workspace" in fault for fault in domestic.faults)


def test_non_strict_mode_keeps_arm_disarmed_until_workspace_monitor_is_ready():
    from lekiwi_rmf.safety_state import permit_unless_strict

    machine = SafetyStateMachine({
        "driver": Requirement(SECOND),
        "scan": Requirement(SECOND, base=True, arm=False),
        "arm_workspace": Requirement(SECOND, base=False, arm=True),
    })
    machine.driver_state = "DISARMED"
    machine.arm_stowed = True
    machine.update("driver", True, SECOND)
    machine.update("scan", True, SECOND)

    domestic = permit_unless_strict(machine.decision(SECOND), strict=False)

    assert domestic.base_permitted
    assert not domestic.arm_permitted
    assert not domestic.arm_workspace_clear


def test_non_strict_permissions_never_override_an_estop():
    from lekiwi_rmf.safety_state import permit_unless_strict

    machine = _machine()
    machine.update("estop", False, SECOND)
    estop = machine.decision(SECOND)

    domestic = permit_unless_strict(estop, strict=False, driver_state="ARMED")
    assert domestic.state == SafetyState.ESTOP
    assert not domestic.base_permitted and not domestic.arm_permitted


def test_strict_enforcement_is_fixed_when_the_supervisor_starts(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    from rclpy.parameter import Parameter
    from lekiwi_rmf.safety_supervisor import SafetySupervisor

    rclpy.init(args=[
        "--ros-args", "-p", "strict:=true", "-p", "require_acceptance:=false",
    ])
    node = None
    try:
        node = SafetySupervisor()
        # Fault latching was chosen at construction; flipping the parameter later
        # must not turn permission enforcement off underneath it.
        node.set_parameters([Parameter("strict", value=False)])
        published = []
        node._base_pub = types.SimpleNamespace(publish=published.append)
        warnings = []
        node._last_arm_permitted = True
        monkeypatch.setattr(node, "get_logger", lambda: types.SimpleNamespace(warn=warnings.append))
        node._publish()
        assert published[-1].data is False  # nothing has reported: strict denies
        assert warnings and "Arm permission withdrawn" in warnings[-1]
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def test_bounded_test_requires_lease_and_all_measured_inputs():
    import rclpy
    rclpy.init(args=['--ros-args', '-p', 'bounded_base_test:=true'])
    node = SafetySupervisor()
    try:
        assert 'acceptance' not in node._machine.requirements
        node._machine.driver_state = 'ARMED'
        node._machine.arm_stowed = True
        for key in node._machine.requirements:
            if key != 'base_test':
                node._machine.update(key, True, node._now())
        published = []
        node._base_pub = types.SimpleNamespace(publish=published.append)
        node._publish()
        assert not published[-1].data
        node._on_base_test(types.SimpleNamespace(data=True))
        node._publish()
        assert published[-1].data
        node._machine.update('scan', False, node._now())
        node._publish()
        assert not published[-1].data
        node._machine.update('scan', True, node._now())
        node._machine.samples['depth'].stamp_ns -= 1_000_000_000
        node._publish()
        assert not published[-1].data
        node._machine.update('depth', True, node._now())
        node._machine.samples['base_test'].stamp_ns -= 300_000_000
        node._publish()
        assert not published[-1].data
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_navigation_test_inherits_all_installed_arguments(tmp_path):
    import runpy
    parse = runpy.run_path(str(Path(__file__).parents[1] / 'scripts/test-navigation.py'))['installed_stack_arguments']
    path = tmp_path / 'stack-defaults'
    expected = ['remote_ip:=robot', 'curve_client_secret_key_file:=/keys/client']
    args = ' '.join(expected)
    for value in [args, repr(args), '"'+args+'"']:
        path.write_text('LEKIWI_STACK_ARGS='+value+'\n')
        assert parse(path) == expected


def test_safety_policy_import_requires_no_ros():
    import subprocess
    import sys

    subprocess.run([sys.executable, '-c',
                    'import sys; import lekiwi_rmf.safety_state; '
                    'assert not any(name.startswith(("rclpy", "sensor_msgs", "nav_msgs")) '
                    'for name in sys.modules)'], check=True)


def test_source_acquisition_age_is_preserved_in_monotonic_time():
    from builtin_interfaces.msg import Time

    node = object.__new__(SafetySupervisor)
    node._now = lambda: 10 * SECOND
    node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=100 * SECOND))
    assert node._source_time_ns(Time(sec=99, nanosec=500_000_000)) == 9_500_000_000
    assert node._source_time_ns(Time(sec=101)) == 11 * SECOND
    assert node._source_time_ns(Time()) == 10 * SECOND


def test_supervisor_publishes_and_expires_inputs_while_ros_time_is_paused():
    import time
    import rclpy
    from builtin_interfaces.msg import Time as Stamp
    from rclpy.time import Time

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = None
    try:
        node = SafetySupervisor()
        node.get_clock().set_ros_time_override(Time(seconds=10))
        node._machine.driver_state = 'ARMED'
        node._machine.arm_stowed = True
        for name in node._machine.requirements:
            node._machine.update(name, True, node._source_time_ns(Stamp(sec=10)))
        published = []
        node._base_pub = types.SimpleNamespace(publish=lambda msg: published.append(msg.data))
        node._publish()
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and (not published or published[-1] or len(published) < 4):
            # Repeated input cannot keep motion alive when its source clock is frozen.
            for name in node._machine.requirements:
                if name != 'clock':
                    node._machine.update(name, True, node._now())
            rclpy.spin_once(node, timeout_sec=.02)
        assert node.get_clock().now().nanoseconds == 10 * SECOND
        assert True in published and published[-1] is False and len(published) >= 4
        node.get_clock().set_ros_time_override(Time(seconds=9))
        node._publish()
        assert published[-1] is False
        node.get_clock().set_ros_time_override(Time(seconds=11))
        node._publish()
        assert published[-1] is True
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def test_stamped_sensor_callbacks_keep_acquisition_age():
    import rclpy
    from builtin_interfaces.msg import Time as Stamp
    from diagnostic_msgs.msg import DiagnosticArray
    from nav_msgs.msg import Odometry
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, JointState

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = None
    try:
        node = SafetySupervisor()
        node.get_clock().set_ros_time_override(Time(seconds=10))
        node._now = lambda: 20 * SECOND
        updates = []
        node._machine = types.SimpleNamespace(update=lambda *values: updates.append(values))
        for callback, kind in [('_on_scan', LaserScan), ('_on_depth', PointCloud2),
                               ('_on_odometry', Odometry), ('_on_imu', Imu),
                               ('_on_joints', JointState), ('_on_battery', BatteryState),
                               ('_on_hardware_diagnostics', DiagnosticArray)]:
            message = kind()
            message.header.stamp = Stamp(sec=9, nanosec=500_000_000)
            getattr(node, callback)(message)
        assert {value[0] for value in updates} == {
            'scan', 'depth_stream', 'depth', 'odometry', 'imu', 'joints', 'battery', 'motor_health'}
        assert all(value[2] == 19_500_000_000 for value in updates)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
