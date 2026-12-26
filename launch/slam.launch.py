"""RTAB-Map visual SLAM and its sensor preprocessing; included by bringup for visual_slam.

RTAB-Map starts only after a real sensor sample: SLAM waits for the sensor it
maps with, the merged lidar/Astra cloud whenever there is a laser, so one
sensor dropping off USB never holds the map (and Nav2) back.
"""

from pathlib import Path
from shlex import quote

import yaml

from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from lekiwi_rmf.launch_gates import gated
from lekiwi_rmf.launch_validation import launch_topology

FRONT_RGB = "/camera/front/image_raw"
FRONT_CAMERA_INFO = "/camera/front/camera_info"
FRONT_DEPTH = "/slam/front_depth/image_raw"


def rtabmap_waits_for_loop(context) -> bool:
    """Localization waits for a verified closure; mapping never does.

    In mapping mode RTAB-Map starts a new session in the same database at once,
    so an unknown environment is mapped from the first observation. A later
    verified loop closure merges it with earlier sessions. Never erase the
    database or invent a map-to-odometry transform.
    """
    return LaunchConfiguration("slam_mode").perform(context) != "mapping"


def _slam(context):
    topology = launch_topology(context)
    package = FindPackageShare("lekiwi_rmf")
    database = LaunchConfiguration("rtabmap_database")
    camera_on, lidar_on, dual_rgbd = topology.camera_on, topology.lidar_on, topology.dual_rgbd
    exploration = yaml.safe_load((Path(package.perform(context)) / 'config/exploration.yaml').read_text())
    search = exploration['robot_explorer']['ros__parameters']['allow_search']
    if type(search) is not bool:
        raise ValueError('allow_search must be a YAML boolean')
    graph_sha256 = LaunchConfiguration('selected_localization_graph', default='').perform(context)
    search = (search and not topology.start_rmf and (not topology.static_map or bool(graph_sha256))
              and camera_on and (topology.sim or dual_rgbd))
    graph_constraint = f' --sha256 {graph_sha256}' if graph_sha256 else ''
    sim_search_depth = search and topology.sim
    wait_for_loop = rtabmap_waits_for_loop(context)
    actions = [] if wait_for_loop else [LogInfo(
        msg="RTAB-Map mapping starts a new session immediately; "
            "a verified loop closure merges it with earlier sessions")]
    if lidar_on:
        actions.append(Node(
            package="lekiwi_rmf", executable="slam_cloud", name="slam_cloud",
            parameters=[{"use_sim_time": topology.sim, "require_arm_stowed": topology.real and camera_on}],
            additional_env={"OPENBLAS_NUM_THREADS": "1"},
            output="screen",
            respawn=True, respawn_delay=2.0,
        ))
    rtabmap = Node(
        package="rtabmap_slam", executable="rtabmap", name="rtabmap",
        prefix=f"/usr/bin/python3 -m lekiwi_rmf.store_lock {quote(database.perform(context))}{graph_constraint} --",
        ros_arguments=["--log-level", "warn"],
        parameters=[PathJoinSubstitution([package, "config", "rtabmap.yaml"]), {
            "use_sim_time": topology.sim,
            # Keep appearance-based retrieval enabled alongside LiDAR ICP.
            # A restarted odometry session cannot use proximity ICP until it
            # has globally relocalized, so the camera must find that first link.
            "database_path": database,
            "subscribe_rgb": camera_on and not dual_rgbd,
            "Reg/Strategy": "2" if camera_on and lidar_on else "0" if camera_on else "1",
            # OpenGV is absent in the packaged core. Native 3D-to-3D visual
            # registration supports both cameras using their measured depth.
            "Vis/EstimationType": "0" if dual_rgbd else "1",
            "subscribe_depth": camera_on and not dual_rgbd,
            # The simulator publishes delayed depth with sensor-data QoS. The
            # projected image retains that reliability setting on its way to SLAM.
            **({"qos_image": 2} if sim_search_depth else {}),
            "subscribe_rgbd": dual_rgbd,
            "rgbd_cameras": 0 if dual_rgbd and not search else 1,
            "subscribe_scan_cloud": lidar_on,
            # A merged base-frame cloud has no single physical sensor origin for 3D free rays.
            **({"Grid/3D": "true", "Grid/Sensor": "1", "Grid/RayTracing": "true",
                "map_always_update": True} if search else {}),
            # Slow RGB-D must match its capture-time scan, rather than wait for
            # an unbounded approximate-sync candidate while short scan queues drain.
            **({"sync_queue_size": 15, "approx_sync_max_interval": 0.15} if search and lidar_on else {}),
            "Rtabmap/MemoryThr": ParameterValue(LaunchConfiguration("rtabmap_wm_nodes"), value_type=str),
            "Mem/IncrementalMemory": str(topology.slam_mapping),
            # ICP proximity closure only searches working memory. Reload the
            # saved scans for lidar mapping so a restart can relocalize against
            # the existing graph.
            "Mem/InitWMWithAllNodes": str(not topology.slam_mapping or lidar_on),
            # Mapping must not wait to recognise a known place first.
            "Rtabmap/StartNewMapOnLoopClosure": str(wait_for_loop).lower(),
        }],
        remappings=[
            ("rgb/image", FRONT_RGB), ("rgb/camera_info", FRONT_CAMERA_INFO),
            ("depth/image", FRONT_DEPTH),
            ("rgbd_images", "/slam/rgbd_images"),
            # Use the native Astra depth, excluding the front view's reprojected merged cloud.
            *([("rgbd_image", "/slam/astra/rgbd_image")] if search and dual_rgbd else []),
            # Whoever owns /map owns what Nav2 plans against: the map server when
            # a floor plan is supplied, RTAB-Map's own grid when the robot draws one.
            ("odom", "/odom"), ("scan_cloud", "/slam/cloud"),
            ("map", "/rtabmap/map" if topology.static_map else "/map"),
        ],
        output="screen",
        respawn=True, respawn_delay=2.0,
    )
    robot_explorer = Node(
        package="lekiwi_rmf", executable="robot_explorer", name="robot_explorer",
        parameters=[PathJoinSubstitution([package, "config", "exploration.yaml"]), {
            "use_sim_time": topology.sim,
            "database_path": database,
            "navigation_params_file": LaunchConfiguration(
                "navigation_params_file", default=PathJoinSubstitution([package, "config", "nav2_params.yaml"])),
            "mapping_max_bytes": ParameterValue(LaunchConfiguration("rtabmap_mapping_max_bytes"), value_type=int),
            "mapping_max_seconds": ParameterValue(LaunchConfiguration("rtabmap_mapping_max_seconds"), value_type=float),
            "allow_exploration": not (topology.static_map or topology.start_rmf),
            "allow_search": search,
            "require_localization_for_search": bool(graph_sha256),
        }],
        # Keep watching mapping transitions even when startup selected localization.
        additional_env={"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"},
        output="screen",
        respawn=True, respawn_delay=2.0,
    )
    # Each optimized graph becomes a map revision; captures are anchored to its nodes.
    spatial_memory = Node(
        package="lekiwi_rmf", executable="spatial_memory", name="spatial_memory",
        parameters=[PathJoinSubstitution([package, "config", "spatial_memory.yaml"]), {
            "use_sim_time": topology.sim,
            "rtabmap_database": database,
        }],
        additional_env={"OPENBLAS_NUM_THREADS": "1"},
        output="screen",
        respawn=True, respawn_delay=2.0,
    )
    sensor_gate = Node(
        package="lekiwi_rmf", executable="readiness_gate", name="wait_for_slam_sensor",
        parameters=[{
            "kind": "topic",
            "topic": "/slam/cloud" if lidar_on else FRONT_DEPTH,
            "topic_type": "cloud" if lidar_on else "image",
        }],
        output="screen",
    )
    actions.extend(gated(sensor_gate, "SLAM sensor", [rtabmap, robot_explorer, spatial_memory]))
    if camera_on:
        # The front camera uses visible range returns. Astra uses its own
        # dense registered depth, sent losslessly from the device at 2 Hz.
        actions.append(Node(
            package="rtabmap_util", executable="pointcloud_to_depthimage", name="slam_front_depth",
            parameters=[{
                "use_sim_time": topology.sim,
                "fixed_frame_id": "odom", "approx": True,
                "decimation": 2, "fill_holes_size": 0 if search else 2,
                "fill_iterations": 0 if search else 1,
                "fill_holes_error": 0.05, "wait_for_transform": 0.1,
                "qos": 2 if sim_search_depth else 1, "qos_camera_info": 1,
                # 25 Hz calibration must survive the slower range/image
                # interval; five metadata samples cover only 0.2 seconds.
                "topic_queue_size": 5, "sync_queue_size": 30,
            }],
            remappings=[("cloud", "/camera/depth/points" if sim_search_depth else "/slam/cloud"),
                        ("camera_info", FRONT_CAMERA_INFO),
                        ("image_raw", FRONT_DEPTH)],
            output="screen",
        ))
    if dual_rgbd:
        # RTAB-Map concatenates equal-sized camera rasters. Astra VGA
        # becomes QVGA, matching the front RGB and its 160x120 depth.
        for camera, source, info_qos, decimation, depth in [
            ("front", "front", 1, 1, FRONT_DEPTH),
            ("astra", "astra/color", 2, 2, "/camera/astra/depth/image_raw"),
        ]:
            actions.append(Node(
                package="rtabmap_sync", executable="rgbd_sync", name=f"slam_{camera}_rgbd",
                parameters=[{
                    "use_sim_time": topology.sim,
                    "approx_sync": True, "approx_sync_max_interval": 0.35,
                    "qos": 1, "qos_camera_info": info_qos,
                    "decimation": decimation, "topic_queue_size": 5, "sync_queue_size": 30,
                }],
                remappings=[("rgb/image", f"/camera/{source}/image_raw"),
                            ("rgb/camera_info", f"/camera/{source}/camera_info"),
                            ("depth/image", depth),
                            ("rgbd_image", f"/slam/{camera}/rgbd_image")],
                output="screen",
            ))
        # The packaged mapper takes an RGBDImages array. rgbdx_sync emits only
        # when every camera delivers, so a wedged camera stopped SLAM; this
        # joins whichever cameras are alive.
        actions.append(Node(
            package="lekiwi_rmf", executable="slam_views", name="slam_rgbd_views",
            parameters=[{"use_sim_time": topology.sim, "approx_sync_max_interval": 0.35}],
            remappings=[("rgbd_image0", "/slam/astra/rgbd_image"),
                        ("rgbd_image1", "/slam/front/rgbd_image"),
                        ("rgbd_images", "/slam/rgbd_images")],
            output="screen",
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_slam)])
