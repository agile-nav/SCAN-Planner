# ============================================================================
# 文件：launch/run_sim.launch.py —— 仿真入口（仅 sim 分支）
#
# 【设计目的】
#   把“仿真节点 + 仿真参数”全部收在本文件里，run.launch.py 保持与真机分支
#   一致。这样主线改 run.launch.py 时，sim 分支的合并冲突几乎为零。
#
# 【怎么用】
#   ros2 launch scan_planner run_sim.launch.py navi_mode:=3 robot:=go2
#
# 【启动内容】
#   mockamap_node / map_pub → pcl_render_node（或 opengl_render_node）
#   → scan_planner_node → closed_loop_controller（或 open_loop_controller）
#   → quadruped_kinematic_sim → body_pose 回灌
#   另含 robot_state_publisher、quadruped_gait_publisher、odom_visualization。
# ============================================================================
"""Simulation entry point, kept separate from the real-robot run.launch.py."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

from robot_profile import (
    as_bool as _as_bool,
    load_robot_profile as _load_robot_profile,
    load_sim_profile as _load_sim_profile,
    profile_params as _profile_params,
    robot_description_command as _robot_description_command,
)


def _setup(context):
    scan_share = get_package_share_directory("scan_planner")
    common_yaml = os.path.join(scan_share, "config", "common.yaml")
    sim_yaml = os.path.join(scan_share, "config", "sim_common.yaml")

    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    if use_sim_time:
        raise RuntimeError(
            "native simulator does not publish /clock; use_sim_time:=true is only "
            "supported by the Gazebo/bridge stack"
        )
    log_level = LaunchConfiguration("log_level").perform(context).strip().lower()
    if log_level not in ("debug", "info", "warn", "error", "fatal"):
        raise RuntimeError("log_level must be one of: debug, info, warn, error, fatal")
    sensor_type = LaunchConfiguration("sensor_type").perform(context)
    controller_mode = LaunchConfiguration("controller_mode").perform(context)
    keypoints_file = LaunchConfiguration("keypoints_file").perform(context)
    reference_path_file = LaunchConfiguration("reference_path_file").perform(context)
    navi_mode = int(LaunchConfiguration("navi_mode").perform(context))
    use_gpu = _as_bool(LaunchConfiguration("use_gpu").perform(context))
    use_pcd_map = _as_bool(LaunchConfiguration("use_pcd_map").perform(context))
    pcd_map_file = LaunchConfiguration("pcd_map_file").perform(context)
    auto_enable = _as_bool(LaunchConfiguration("auto_enable").perform(context))
    map_x = float(LaunchConfiguration("map_size_x").perform(context))
    map_y = float(LaunchConfiguration("map_size_y").perform(context))
    map_z = float(LaunchConfiguration("map_size_z").perform(context))
    obstacle_number = int(LaunchConfiguration("obstacle_number").perform(context))

    if sensor_type not in ("lidar", "depth"):
        raise RuntimeError("sensor_type must be 'lidar' or 'depth'")
    if controller_mode not in ("open_loop", "closed_loop"):
        raise RuntimeError("controller_mode must be 'open_loop' or 'closed_loop'")
    if navi_mode not in (1, 2, 3):
        raise RuntimeError("navi_mode must be 1, 2, or 3")
    if navi_mode == 2 and (not keypoints_file or not os.path.isfile(keypoints_file)):
        raise RuntimeError(
            "navi_mode=2 requires keypoints_file to reference a ROS 2 parameter YAML"
        )
    if reference_path_file and navi_mode != 3:
        raise RuntimeError("reference_path_file is only valid when navi_mode=3")
    if reference_path_file and not os.path.isfile(reference_path_file):
        raise RuntimeError(
            "reference_path_file must reference an existing ROS 2 parameter YAML"
        )
    if use_pcd_map and (not pcd_map_file or not os.path.isfile(pcd_map_file)):
        raise RuntimeError(
            "use_pcd_map=true requires pcd_map_file to reference an existing PCD file"
        )

    robot = LaunchConfiguration("robot").perform(context).strip() or "a2"
    profile = {} if robot == "none" else _load_robot_profile(scan_share, robot)
    sim_profile = {} if robot == "none" else _load_sim_profile(scan_share, robot)
    robot_meta = sim_profile.get("robot") if robot != "none" else None
    if robot != "none" and not robot_meta:
        raise RuntimeError("sim robot profile '%s' is missing the 'robot' metadata" % robot)
    profile_topics = profile.get("robot_topics", {}) or {}

    mode_default_init = (-19.0, 1.0, 0.25) if navi_mode == 1 else (-5.5, 5.5, 0.5)
    profile_init = profile_topics.get("init")
    if profile_init is not None and len(profile_init) != 3:
        raise RuntimeError("robot_topics.init must be a [x, y, z] list")
    fallback_init = tuple(profile_init) if profile_init else tuple(mode_default_init)
    initial_position = []
    for name, default in zip(("init_x", "init_y", "init_z"), fallback_init):
        value = LaunchConfiguration(name).perform(context)
        initial_position.append(default if value == "" else float(value))
    init_x, init_y, init_z = initial_position

    use_pcd_terrain = LaunchConfiguration("use_pcd_terrain").perform(context) == "true"
    pcd_terrain_file = LaunchConfiguration("pcd_terrain_file").perform(context)
    common = {"use_sim_time": use_sim_time}
    motion_default = auto_enable

    def log_args(node_name):
        return ["--ros-args", "--log-level", f"{node_name}:={log_level}"]

    sensor_pose_topic = "/quad_0/camera_pose" if sensor_type == "depth" else "/quad_0/lidar_pose"

    actions = [
        LogInfo(msg=(
            f"[scan_planner-sim] robot={robot} navi_mode={navi_mode} "
            f"sensor={sensor_type} controller={controller_mode} gpu={use_gpu} "
            f"pcd_map={use_pcd_map} motion_enabled={motion_default} "
            f"init=({init_x:.2f},{init_y:.2f},{init_z:.2f})"
        )),
    ]

    # ---------- 地图源 ----------
    if use_pcd_map:
        actions.append(
            Node(
                package="map_generator",
                executable="map_pub",
                name="map_pub",
                namespace="map_generator",
                output="screen",
                arguments=log_args("map_pub"),
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "file_name": pcd_map_file,
                    "frame_id": "world",
                    "publish_rate": 0.2,
                    "downsample_res": 0.1,
                }],
            )
        )
    else:
        actions.append(
            Node(
                package="mockamap",
                executable="mockamap_node",
                name="mockamap_node",
                output="screen",
                arguments=log_args("mockamap_node"),
                parameters=[
                    common_yaml,
                    sim_yaml,
                    _profile_params(sim_profile, "mockamap_node"),
                    {
                        "use_sim_time": use_sim_time,
                        "x_length": int(map_x),
                        "y_length": int(map_y),
                        "z_length": int(map_z),
                        "obstacle_number": obstacle_number,
                    },
                ],
                remappings=[("mock_map", "/map_generator/global_cloud")],
            )
        )

    # ---------- 传感器仿真 ----------
    actions.append(
        Node(
            package="local_sensing_node",
            executable="opengl_render_node" if use_gpu else "pcl_render_node",
            name="pcl_render_node",
            output="screen",
            arguments=log_args("pcl_render_node"),
            parameters=[
                common_yaml,
                sim_yaml,
                _profile_params(sim_profile, "pcl_render_node"),
                {
                    "use_sim_time": use_sim_time,
                    "sensor_type": sensor_type,
                    "body_pose_topic": "body_pose",
                    "map.x_size": map_x,
                    "map.y_size": map_y,
                    "map.z_size": map_z,
                    "use_global_map_topic": True,
                    "pcd_map_file": pcd_map_file if use_pcd_map else "",
                },
            ],
            remappings=[
                ("global_map", "/map_generator/global_cloud"),
                ("body_pose", "/quad_0/body_pose"),
                ("cloud", "/quad_0/cloud"),
                ("sensor_cloud", "/quad_0/sensor_cloud"),
                ("depth", "/quad_0/depth"),
                ("dyn_cloud", "/quad_0/dyn_cloud"),
                ("uav_cloud", "/quad_0/uav_cloud"),
            ],
        )
    )

    # ---------- 里程计可视化（可选） ----------
    actions.append(
        Node(
            package="odom_visualization",
            executable="odom_visualization",
            name="odom_visualization",
            output="screen",
            arguments=log_args("odom_visualization"),
            parameters=[
                common_yaml,
                sim_yaml,
                _profile_params(sim_profile, "odom_visualization"),
                common,
            ],
            remappings=[
                ("body_pose", "/quad_0/body_pose"),
                ("pose", "/quad_0/pose"),
                ("path", "/quad_0/path"),
                ("velocity", "/quad_0/velocity"),
                ("trajectory", "/quad_0/trajectory"),
                ("robot", "/quad_0/robot"),
                ("height", "/quad_0/height"),
            ],
        )
    )

    # ---------- 规划器 ----------
    planner_overrides = {
        **common,
        "fsm.navi_mode": navi_mode,
        "fsm.motion_enabled_default": motion_default,
        "grid_map.sensor_type": sensor_type,
        "grid_map.cloud_is_world": True,
        "grid_map.need_extrinsic": False,
    }
    actions.append(
        Node(
            package="scan_planner",
            executable="scan_planner_node",
            name="scan_planner_node",
            output="screen",
            arguments=log_args("scan_planner_node"),
            parameters=[common_yaml, _profile_params(profile, "scan_planner_node")]
            + ([keypoints_file] if keypoints_file else [])
            + [planner_overrides],
            remappings=[
                ("body_pose", "/quad_0/body_pose"),
                ("sensor_pose", sensor_pose_topic),
                ("cloud", "/quad_0/cloud"),
                ("depth", "/quad_0/depth"),
                ("motion_enabled", "/motion_enabled"),
                ("move_base_simple/goal", "/move_base_simple/goal"),
                ("initial_path", "/global_path"),
                ("local_path", "/local_path"),
            ],
        )
    )

    # ---------- 控制器 ----------
    if controller_mode == "open_loop":
        actions.append(
            Node(
                package="scan_planner",
                executable="open_loop_controller",
                name="open_loop_controller",
                output="screen",
                arguments=log_args("open_loop_controller"),
                parameters=[
                    common_yaml,
                    common,
                    {"init_x": init_x, "init_y": init_y, "init_z": init_z},
                ],
                remappings=[
                    ("planning/bspline", "/planning/bspline"),
                    ("body_pose", "/quad_0/body_pose"),
                ],
            )
        )
    else:
        actions.append(
            Node(
                package="scan_planner",
                executable="closed_loop_controller",
                name="closed_loop_controller",
                output="screen",
                arguments=log_args("closed_loop_controller"),
                parameters=[
                    common_yaml,
                    _profile_params(profile, "closed_loop_controller"),
                    common,
                    {"motion_enabled_default": motion_default},
                ],
                remappings=[
                    ("body_pose", "/quad_0/body_pose"),
                    ("cmd_vel", "/quad_0/cmd_vel"),
                    ("motion_enabled", "/motion_enabled"),
                ],
            )
        )
        actions.append(
            Node(
                package="scan_planner",
                executable="quadruped_kinematic_sim",
                name="quadruped_kinematic_sim",
                output="screen",
                arguments=log_args("quadruped_kinematic_sim"),
                parameters=[
                    common_yaml,
                    sim_yaml,
                    _profile_params(sim_profile, "quadruped_kinematic_sim"),
                    common,
                    {
                        "init_x": init_x,
                        "init_y": init_y,
                        "init_z": init_z,
                        "use_pcd_terrain": use_pcd_terrain,
                        "pcd_terrain_file": pcd_terrain_file,
                        "publish_tf": False,
                    },
                ],
                remappings=[
                    ("body_pose", "/quad_0/body_pose"),
                    ("cmd_vel", "/quad_0/cmd_vel"),
                ],
            )
        )

    # ---------- 机器人模型 + 步态动画 ----------
    if robot != "none":
        actions.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                arguments=log_args("robot_state_publisher"),
                parameters=[
                    common,
                    {"robot_description": Command(_robot_description_command(robot_meta))},
                ],
            )
        )
        actions.append(
            Node(
                package="scan_planner",
                executable="quadruped_gait_publisher",
                name="quadruped_gait_publisher",
                output="screen",
                arguments=log_args("quadruped_gait_publisher"),
                parameters=[
                    common_yaml,
                    sim_yaml,
                    _profile_params(sim_profile, "quadruped_gait_publisher"),
                    common,
                ],
                remappings=[("body_pose", "/quad_0/body_pose")],
            )
        )

    # ---------- 可选：示例参考路径 ----------
    if reference_path_file:
        actions.append(
            Node(
                package="scan_planner",
                executable="reference_path_publisher.py",
                name="reference_path_publisher",
                output="screen",
                arguments=log_args("reference_path_publisher"),
                parameters=[reference_path_file, common],
                remappings=[
                    ("body_pose", "/quad_0/body_pose"),
                    ("initial_path", "/global_path"),
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("navi_mode", default_value="3"),
            DeclareLaunchArgument("sensor_type", default_value="lidar"),
            DeclareLaunchArgument("controller_mode", default_value="closed_loop"),
            DeclareLaunchArgument("robot", default_value="a2"),
            DeclareLaunchArgument("keypoints_file", default_value=""),
            DeclareLaunchArgument("reference_path_file", default_value=""),
            DeclareLaunchArgument("use_gpu", default_value="false"),
            DeclareLaunchArgument("use_pcd_map", default_value="false"),
            DeclareLaunchArgument("pcd_map_file", default_value=""),
            DeclareLaunchArgument("map_size_x", default_value="40.0"),
            DeclareLaunchArgument("map_size_y", default_value="40.0"),
            DeclareLaunchArgument("map_size_z", default_value="5.0"),
            DeclareLaunchArgument("obstacle_number", default_value="500"),
            DeclareLaunchArgument("init_x", default_value=""),
            DeclareLaunchArgument("init_y", default_value=""),
            DeclareLaunchArgument("init_z", default_value=""),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument("auto_enable", default_value="true"),
            DeclareLaunchArgument("use_pcd_terrain", default_value="false"),
            DeclareLaunchArgument("pcd_terrain_file", default_value=""),
            OpaqueFunction(function=_setup),
        ]
    )
