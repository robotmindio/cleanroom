"""Keep launch dependency gates tied to concrete ROS message types."""

import json
import os
import pathlib
import types

import pytest

from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from lifecycle_msgs.msg import State
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image, JointState, LaserScan, PointCloud2

from launch_snapshot import find_node, find_nodes, gate_stage, resolve_bringup
from lekiwi_rmf.launch_gates import after_success
from lekiwi_rmf.readiness_gate import ReadinessGate, TOPIC_TYPES, topic_qos


ROOT = pathlib.Path(__file__).parents[1]


def test_readiness_gate_supports_the_bringup_dependencies():
    assert set(TOPIC_TYPES) == {"image", "odom", "map", "scan", "cloud"}
    assert '<exec_depend>rtabmap_msgs</exec_depend>' in (ROOT / "package.xml").read_text()


def test_topic_gate_requires_semantically_usable_messages():
    gate = ReadinessGate.__new__(ReadinessGate)
    image = Image()
    gate._on_message(image)
    assert not gate._ready
    image.width, image.height, image.step, image.encoding, image.data = 1, 1, 3, "rgb8", [0, 0, 0]
    gate._on_message(image)
    assert gate._ready

    grid = OccupancyGrid()
    gate._on_message(grid)
    assert not gate._ready
    grid.info.width = grid.info.height = 1
    grid.info.resolution = 0.05
    grid.data = [0]
    gate._on_message(grid)
    assert gate._ready

    odom = Odometry()
    gate._on_message(odom)
    assert not gate._ready
    odom.child_frame_id = "base_footprint"
    odom.pose.pose.orientation.w = 1.0
    gate._on_message(odom)
    assert gate._ready

    scan = LaserScan()
    scan.range_min, scan.range_max = 0.02, 12.0
    scan.ranges = [float("inf"), 0.0]
    gate._on_message(scan)
    assert not gate._ready
    scan.ranges = [float("inf"), 1.5]
    gate._on_message(scan)
    assert gate._ready

    cloud = PointCloud2()
    gate._on_message(cloud)
    assert not gate._ready
    cloud.width, cloud.height, cloud.data = 1, 1, b"\0" * 12
    gate._on_message(cloud)
    assert gate._ready


def test_joint_state_gate_waits_for_fresh_complete_samples():
    gate = ReadinessGate.__new__(ReadinessGate)
    gate._required_joint_names = ("arm_shoulder_lift", "arm_gripper")
    gate._minimum_joint_samples = 2
    gate._joint_samples = 0
    gate._last_joint_stamp = 0
    gate._ready = False
    message = JointState()
    message.name = list(gate._required_joint_names)
    message.position = [0.2, 0.0]

    message.header.stamp.sec = 1
    gate._on_joint_states(message)
    assert not gate._ready
    message.header.stamp.nanosec = 1
    gate._on_joint_states(message)
    assert gate._ready

    message.name = ["arm_shoulder_lift"]
    message.position = [0.2]
    message.header.stamp.nanosec = 2
    gate._on_joint_states(message)
    assert not gate._ready
    assert gate._joint_samples == 0


def test_scan_readiness_matches_best_effort_laser_drivers():
    assert topic_qos("scan").reliability == ReliabilityPolicy.BEST_EFFORT


def test_map_readiness_receives_rtabmaps_latched_grid():
    assert topic_qos("map").durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert topic_qos("image").durability == DurabilityPolicy.VOLATILE
    assert topic_qos("image").reliability == ReliabilityPolicy.BEST_EFFORT


def test_map_gate_requests_the_saved_rtabmap_grid_once():
    from rclpy.task import Future

    class Client:
        def __init__(self):
            self.requests = []

        def service_is_ready(self):
            return True

        def call_async(self, request):
            self.requests.append(request)
            return Future()

    gate = ReadinessGate.__new__(ReadinessGate)
    gate._ready = False
    gate._map_publish_requested = False
    gate._map_publish_at = 0.0
    gate._map_future = None
    gate._map_publish_client = Client()

    gate._request_map_publication()
    gate._request_map_publication()

    assert len(gate._map_publish_client.requests) == 1
    request = gate._map_publish_client.requests[0]
    assert (request.global_map, request.optimized, request.graph_only) == (True, True, False)


def test_rtabmap_restarts_after_a_runtime_exit():
    mapper = find_node(resolve_bringup(profile="sim"), name="rtabmap")
    assert (mapper["respawn"], mapper["respawn_delay"]) == (True, 2.0)


def test_map_gate_retries_when_the_publish_service_call_fails():
    warnings = []
    gate = ReadinessGate.__new__(ReadinessGate)
    gate._map_publish_requested = True
    gate.get_logger = lambda: types.SimpleNamespace(warning=warnings.append)

    from rclpy.task import Future
    gate._map_future = Future()
    gate._map_future.set_exception(RuntimeError("service unavailable"))
    gate._map_publication_finished(gate._map_future)

    assert not gate._map_publish_requested
    assert "service unavailable" in warnings[0]


def test_nav_action_is_not_ready_until_lifecycle_node_is_active():
    class Future:
        def __init__(self, state):
            self.state = state

        def done(self):
            return True

        def result(self):
            return types.SimpleNamespace(
                current_state=types.SimpleNamespace(id=self.state)
            )

    gate = ReadinessGate.__new__(ReadinessGate)
    gate._ready = False
    gate._action_client = types.SimpleNamespace(wait_for_server=lambda **_: True)
    gate._lifecycle_client = types.SimpleNamespace(
        wait_for_service=lambda **_: True,
        call_async=lambda _request: Future(State.PRIMARY_STATE_INACTIVE),
    )
    gate._lifecycle_future = None
    gate._check_action()
    gate._check_action()
    assert not gate._ready

    gate._lifecycle_client.call_async = lambda _request: Future(
        State.PRIMARY_STATE_ACTIVE
    )
    gate._check_action()
    gate._check_action()
    assert gate._ready


def test_failed_gate_does_not_start_its_dependents():
    after_camera = after_success("camera", ["rtabmap"])
    running_context = types.SimpleNamespace(is_shutdown=False)
    assert after_camera(types.SimpleNamespace(returncode=0), running_context) == ["rtabmap"]

    failure = after_camera(types.SimpleNamespace(returncode=1), running_context)
    assert len(failure) == 1
    assert "dependents remain stopped" in failure[0].msg[0].text


def test_safety_supervisor_is_not_blocked_by_map_relocalization():
    for profile in ("sim", "wired", "split"):
        records = resolve_bringup(profile=profile)
        joint_stage = gate_stage(records, "wait_for_stable_joint_states")["start"]
        assert [node["name"] for node in find_nodes(joint_stage)] == ["safety_supervisor"]
        assert not find_nodes(gate_stage(records, "wait_for_map")["start"], name="safety_supervisor")
        assert not find_nodes(gate_stage(records, "wait_for_odom")["start"], name="safety_supervisor")


def test_shutdown_gate_does_not_start_dependents():
    after_camera = after_success("camera", ["rtabmap"])
    assert after_camera(
        types.SimpleNamespace(returncode=0), types.SimpleNamespace(is_shutdown=True)
    ) == []
    assert after_camera(
        types.SimpleNamespace(returncode=130), types.SimpleNamespace(is_shutdown=False)
    ) == []


def test_simulation_base_controller_consumes_only_the_guarded_velocity_topic():
    controller = (ROOT / "lekiwi_rmf" / "sim_omni_controller.py").read_text()
    assert '"/cmd_vel_safe"' in controller
    assert '"/cmd_vel"' not in controller
    simulation = resolve_bringup(profile="sim")
    bridges = [argument for node in find_nodes(simulation, node="ros_gz_bridge/parameter_bridge")
               for argument in node["arguments"]]
    assert "/sim/sim_base_left_wheel/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double" in bridges
    # Real LD06 and simulated Gazebo scans both pass through body masking.
    for arguments, scan in (({"profile": "sim"}, "/sim/scan_raw"),
                            ({"profile": "wired", "laser_source": "ld06"}, "/lidar/scan_raw"),
                            ({"profile": "split"}, "/pi/lidar/scan")):
        records = resolve_bringup(**arguments)
        assert find_node(records, name="scan_self_filter")["parameters"]["input_topic"] == scan
        assert not any(remap[1] == "/scan" for node in find_nodes(records) for remap in node["remappings"]
                       if node["name"] != "free_space")
    lidar = find_node(resolve_bringup(profile="wired", laser_source="ld06"), name="ld06_lidar")
    assert lidar["parameters"]["topic_name"] == "/lidar/scan_raw"


def test_simulation_uses_a_database_separate_from_the_real_robot():
    for profile, database in (("sim", "lekiwi_rtabmap_sim.db"), ("wired", "lekiwi_rtabmap_floor_v2.db")):
        records = resolve_bringup(profile=profile)
        for name in ("rtabmap", "robot_explorer"):
            assert find_node(records, name=name)["parameters"]["database_path"] == (
                f"$(env HOME)/.ros/{database}")


def test_moveit_receives_a_lowercase_sim_argument():
    for profile, sim in (("sim", "true"), ("wired", "false")):
        stage = gate_stage(resolve_bringup(profile=profile, start_moveit="true"), "wait_for_arm_controller")
        (moveit,) = stage["start"]
        assert moveit["include"] == "$(share lekiwi_rmf)/launch/moveit.launch.py"
        assert moveit["arguments"]["sim"] == sim


def test_simulation_exports_a_resource_path_for_vendored_cad_meshes():
    spawner = find_node(resolve_bringup(profile="sim"), node="ros_gz_sim/create")
    assert spawner["env"]["GZ_SIM_RESOURCE_PATH"].split(os.pathsep)[-1] == "$(share lekiwi_rmf)/.."
    assert spawner["env"]["GZ_SIM_SYSTEM_PLUGIN_PATH"].split(os.pathsep)[-1] == (
        "$(prefix lekiwi_rmf)/lib/lekiwi_rmf")


def test_simulation_selects_ogre2_without_an_unsupported_host_override():
    source = (ROOT / "worlds" / "cleanroom.sdf").read_text()
    assert "<render_engine>ogre2</render_engine>" in source
    assert "render_engine_api_backend" not in source


def test_rviz_replaces_only_the_recorded_instance():
    source = (ROOT / "scripts" / "rviz.sh").read_text()
    assert "rviz_pid_file" in source
    assert "pgrep -f" not in source
    assert 'printf \'%s\\n\' "$$" > "$rviz_pid_file"' in source


def test_camera_supervisor_uses_a_valid_compressed_parameter_name():
    source = (ROOT / "scripts" / "camera-supervisor.sh").read_text()
    assert '"image_raw.compressed.jpeg_quality:=$jpeg_quality"' in source
    assert '".image_raw.compressed.jpeg_quality:=$jpeg_quality"' not in source


def test_camera_safety_path_keeps_only_the_latest_frame():
    relay = (ROOT / "lekiwi_rmf" / "camera_relay.py").read_text()
    free_space = (ROOT / "scripts" / "free_space.py").read_text()
    assert "self.raw_qos = QoSProfile(depth=1" in relay
    assert "camera_qos = QoSProfile(depth=1" in free_space


def test_pi_camera_service_uses_the_low_latency_calibrated_front_size():
    source = (ROOT / "launch" / "pi_cameras.launch.py").read_text()
    assert '"--frame", "front_camera_optical_frame", "--size", "[320, 240]"' in source


def test_long_lived_nodes_have_idempotent_ros_shutdown():
    for relative_path in (
        "lekiwi_rmf/cmd_vel_mux.py",
        "lekiwi_rmf/driver.py",
        "lekiwi_rmf/readiness_gate.py",
    ):
        source = (ROOT / relative_path).read_text()
        assert "rclpy.try_shutdown()" in source
    assert "A timer already in flight" in (ROOT / "lekiwi_rmf/cmd_vel_mux.py").read_text()


def test_interrupted_readiness_gate_is_not_a_successful_dependency():
    source = (ROOT / "lekiwi_rmf/readiness_gate.py").read_text()
    assert "raise SystemExit(130)" in source


def test_real_driver_respawns_promptly_and_backs_off_connects_itself():
    for profile in ("wired", "split"):
        driver = find_node(resolve_bringup(profile=profile), node="lekiwi_rmf/lekiwi_driver")
        assert (driver["respawn"], driver["respawn_delay"]) == (True, 2.0)


def test_readiness_gate_exits_nonzero_when_ros_shuts_down_before_ready(monkeypatch):
    import lekiwi_rmf.readiness_gate as gate

    node = types.SimpleNamespace(_ready=False, destroy_node=lambda: None)
    monkeypatch.setattr(gate, "ReadinessGate", lambda: node)
    monkeypatch.setattr(gate, "rclpy", types.SimpleNamespace(
        init=lambda args=None: None,
        ok=lambda: False,  # the context is already shut down
        spin_once=lambda *_args, **_kwargs: None,
        try_shutdown=lambda: None,
    ))

    with pytest.raises(SystemExit) as exited:
        gate.main()
    assert exited.value.code == 1

    node._ready = True
    gate.main()  # a ready dependency is the only successful exit


def test_mapping_never_waits_for_a_known_place_and_never_touches_the_database(tmp_path):
    import runpy
    import sqlite3
    from launch import LaunchContext

    waits_for_loop = runpy.run_path(str(ROOT / "launch/slam.launch.py"))["rtabmap_waits_for_loop"]
    database = tmp_path / "map.db"
    with sqlite3.connect(database) as connection:
        connection.execute("CREATE TABLE Node(id INTEGER PRIMARY KEY)")
        connection.executemany("INSERT INTO Node VALUES(?)", [(i,) for i in range(1, 101)])
    original = database.read_bytes()
    context = LaunchContext()
    context.launch_configurations.update(slam_mode="mapping", rtabmap_database=str(database))
    # A populated map from another place must not stop an unknown one being mapped.
    assert waits_for_loop(context) is False
    context.launch_configurations["slam_mode"] = "localization"
    assert waits_for_loop(context) is True
    assert database.read_bytes() == original


def test_immediate_mapping_session_is_reported_and_reaches_the_mapper():
    records = resolve_bringup(profile="sim")
    assert {"log": "RTAB-Map mapping starts a new session immediately; "
                   "a verified loop closure merges it with earlier sessions"} in records
    mapper = find_node(records, name="rtabmap")
    assert mapper["parameters"]["Rtabmap/StartNewMapOnLoopClosure"] == "false"
    mapper = find_node(resolve_bringup(profile="sim", slam_mode="localization"), name="rtabmap")
    assert mapper["parameters"]["Rtabmap/StartNewMapOnLoopClosure"] == "true"


def test_lost_lifecycle_reply_is_retried_without_pretending_ready(monkeypatch):
    from rclpy.task import Future
    import lekiwi_rmf.readiness_gate as module

    now = [10.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    replies = [Future(), Future()]
    calls = []
    gate = ReadinessGate.__new__(ReadinessGate)
    gate._ready = False
    gate._lifecycle_future = None
    gate._action_client = types.SimpleNamespace(wait_for_server=lambda **_: True)
    gate._lifecycle_client = types.SimpleNamespace(wait_for_service=lambda **_: True,
        call_async=lambda request: calls.append(request) or replies[len(calls) - 1])
    gate.get_logger = lambda: types.SimpleNamespace(warning=lambda _: None)
    gate._check_action()
    now[0] += 4
    gate._check_action()
    assert replies[0].cancelled() and len(calls) == 2 and not gate._ready
    replies[1].set_result(types.SimpleNamespace(current_state=types.SimpleNamespace(id=State.PRIMARY_STATE_ACTIVE)))
    gate._check_action()
    assert gate._ready


@pytest.mark.parametrize('lost_reply', [True, False])
def test_map_publication_retries_until_a_valid_grid_arrives(monkeypatch, lost_reply):
    from rclpy.task import Future
    import lekiwi_rmf.readiness_gate as module

    now = [10.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    replies = [Future(), Future()]
    requests = []
    gate = ReadinessGate.__new__(ReadinessGate)
    gate._ready = gate._map_publish_requested = False
    gate._map_future = None
    gate.get_logger = lambda: types.SimpleNamespace(warning=lambda _: None, info=lambda _: None)
    gate._map_publish_client = types.SimpleNamespace(service_is_ready=lambda: True,
        call_async=lambda request: requests.append(request) or replies[len(requests) - 1])
    gate._request_map_publication()
    if not lost_reply:
        replies[0].set_result(object())
    now[0] += 4
    gate._request_map_publication()
    assert len(requests) == 2 and not gate._ready
    grid = OccupancyGrid()
    grid.info.width = grid.info.height = 1
    grid.info.resolution = 0.05
    grid.data = [0]
    gate._on_message(grid)
    now[0] += 4
    gate._request_map_publication()
    assert len(requests) == 2 and gate._ready


def test_navigation_and_mapping_children_recover_after_exit():
    records = resolve_bringup(profile='sim')
    for name in ('cmd_vel_mux', 'slam_cloud', 'robot_explorer', 'exploration_owner_guard'):
        node = find_node(records, name=name)
        assert (node['respawn'], node['respawn_delay']) == (True, 2.0)


@pytest.mark.parametrize('available', [False, True])
def test_stack_readiness_bounds_rpc_traffic_even_with_immediate_callbacks(monkeypatch, available):
    from concurrent.futures import Future
    from types import SimpleNamespace
    import lekiwi_rmf.stack_readiness as module

    now = [0.0]
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    sent, probes = [], []

    def ready():
        probes.append(now[0])
        return available

    def request(_):
        sent.append(now[0])
        reply = Future()
        reply.set_result(SimpleNamespace(current_state=SimpleNamespace(id=1)))
        return reply

    node = SimpleNamespace(_lifecycle_clients={'planner_server': SimpleNamespace(
        service_is_ready=ready, call_async=request)}, requests={}, states={}, _lifecycle_next_query={})
    # An arbitrarily busy image/laser graph must not turn into 1,000 RPCs/sec.
    for tick in range(1000):
        now[0] = tick / 1000
        assert 'not confirmed active' in module.StackReadiness.reason(node, armed=False, exploration=False)
    assert probes == [0., .25, .5, .75]
    assert len(sent) == (4 if available else 0)


def test_stack_readiness_requires_a_current_anchored_pose():
    from rclpy.context import Context
    from lekiwi_rmf.spatial_anchors import SCHEMA
    from lekiwi_rmf.srv import QuerySpatial
    from lekiwi_rmf.stack_readiness import StackReadiness

    context = Context()
    context.init()
    node = StackReadiness(stores=('spatial_memory',), context=context)
    try:
        _, request, interpret = node._store_queries['spatial_memory']
        assert json.loads(request.request_json) == {'op': 'pose'}
        assert not interpret(QuerySpatial.Response(detail='localization unavailable'))
        assert interpret(QuerySpatial.Response(success=True, response_json=json.dumps({'schema': SCHEMA})))
    finally:
        node.destroy_node()
        context.shutdown()


def test_stack_readiness_keeps_the_rpc_timeout_and_retries_a_lost_reply(monkeypatch):
    from concurrent.futures import Future
    from types import SimpleNamespace
    import lekiwi_rmf.stack_readiness as module

    now, replies, expired = [0.0], [], []
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: now[0]))

    def request(_):
        replies.append(Future())
        return replies[-1]

    node = SimpleNamespace(_lifecycle_clients={'planner_server': SimpleNamespace(
        service_is_ready=lambda: True, call_async=request, remove_pending_request=expired.append)},
        requests={}, states={}, _lifecycle_next_query={})
    for stamp in (0., .25, 1., 2.99):
        now[0] = stamp
        assert 'not confirmed active' in module.StackReadiness.reason(node, armed=False, exploration=False)
    assert len(replies) == 1
    now[0] = 3.
    assert 'not confirmed active' in module.StackReadiness.reason(node, armed=False, exploration=False)
    assert len(replies) == 2 and replies[0].cancelled() and expired == replies[:1]
