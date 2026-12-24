# ============================================================================
# 文件：launch/run.launch.py —— 真机规划器主启动入口
#
# 【怎么用】
#   ros2 launch scan_planner run.launch.py navi_mode:=3 robot:=a2
#   ros2 launch scan_planner run.launch.py navi_mode:=3 robot:=a2 final_arrival_policy:=current
#   （不传 final_arrival_policy 时使用 common.yaml 中的值）
#
# 【这个文件做的事情】
#   1. 叠加 common.yaml → 机型档案 → 命令行参数
#   2. 启动规划器 scan_planner_node
#   3. 启动控制器（open_loop / closed_loop）
#   4. 可选：启动 reference_path_publisher（navi_mode=3 的示例/测试路径）
#
# 【说明】仿真栈（Gazebo、传感器仿真、假机器人、步态动画、机型模型显示）
#   已迁移到独立分支 sim；本文件只保留真机路径。
# ============================================================================
"""Main ROS 2 launch entry point for the real-robot planner."""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_profile import (
    as_bool as _as_bool,
    load_robot_profile as _load_robot_profile,
    profile_params as _profile_params,
)


def _setup(context):
    scan_share = get_package_share_directory("scan_planner")
    common_yaml = os.path.join(scan_share, "config", "common.yaml")
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    log_level = LaunchConfiguration("log_level").perform(context).strip().lower()
    if log_level not in ("debug", "info", "warn", "error", "fatal"):
        raise RuntimeError("log_level must be one of: debug, info, warn, error, fatal")
    sensor_type = LaunchConfiguration("sensor_type").perform(context)
    controller_mode = LaunchConfiguration("controller_mode").perform(context)
    keypoints_file = LaunchConfiguration("keypoints_file").perform(context)
    reference_path_file = LaunchConfiguration("reference_path_file").perform(context)
    navi_mode = int(LaunchConfiguration("navi_mode").perform(context))
    final_arrival_policy = (
        LaunchConfiguration("final_arrival_policy").perform(context).strip()
    )
    if final_arrival_policy not in ("", "current", "legacy_3099824"):
        raise RuntimeError(
            "final_arrival_policy must be empty, 'current', or 'legacy_3099824'"
        )
    speed_limit_text = LaunchConfiguration("speed_limit").perform(context).strip()
    speed_limit_override = None
    if speed_limit_text:
        try:
            speed_limit_override = float(speed_limit_text)
        except ValueError as exc:
            raise RuntimeError("speed_limit must be a number in m/s") from exc
        if not math.isfinite(speed_limit_override) or speed_limit_override <= 0.0:
            raise RuntimeError("speed_limit must be a positive finite value in m/s")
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

    # 机型档案：默认 a2；robot:=none 表示不叠加档案（只用 common.yaml）。
    robot = LaunchConfiguration("robot").perform(context).strip() or "a2"
    profile = {} if robot == "none" else _load_robot_profile(scan_share, robot)
    profile_topics = profile.get("robot_topics", {}) or {}

    # 初始位置：命令行 > 档案 robot_topics.init > 按导航模式的默认值。
    # 只有 open_loop_controller 使用它；真机位姿由 LIO/驱动提供。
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

    # 真机话题名：机型档案 robot_topics 优先，否则使用 A2/LIO 的默认约定。
    body_pose = profile_topics.get("body_pose", "/lio/robo/odom")
    sensor_pose = profile_topics.get("sensor_pose", "/lio/imu/odom")
    cloud = profile_topics.get("cloud", "/lio/cloud_world")
    depth = profile_topics.get("depth", "/camera/aligned_depth_to_color/image_raw")
    cmd_vel = profile_topics.get("cmd_vel", "/cmd_vel")
    motion_enabled = profile_topics.get("motion_enabled", "/motion_enabled")
    cloud_is_world = bool(profile_topics.get("cloud_is_world", True))
    need_extrinsic = bool(profile_topics.get("need_extrinsic", True))

    common = {"use_sim_time": use_sim_time}

    def log_args(node_name):
        return ["--ros-args", "--log-level", f"{node_name}:={log_level}"]

    planner_overrides = {
        **common,
        "fsm.navi_mode": navi_mode,
        # 真机始终等待外部 /motion_enabled=true（遥控器 START / 按 B）。
        "fsm.motion_enabled_default": False,
        "grid_map.sensor_type": sensor_type,
        "grid_map.cloud_is_world": cloud_is_world,
        "grid_map.need_extrinsic": need_extrinsic,
    }
    if speed_limit_override is not None:
        planner_overrides["fsm.speed_limit"] = speed_limit_override

    controller_overrides = {"motion_enabled_default": False}
    if final_arrival_policy:
        controller_overrides["final_arrival_policy"] = final_arrival_policy

    actions = [
        LogInfo(msg=(
            f"[scan_planner] startup robot={robot} navi_mode={navi_mode} "
            f"sensor={sensor_type} controller={controller_mode} "
            f"final_arrival_policy={final_arrival_policy or 'from-config'} "
            f"log_level={log_level} init=({init_x:.2f},{init_y:.2f},{init_z:.2f})"
        )),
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
                ("body_pose", body_pose),
                ("sensor_pose", sensor_pose),
                ("cloud", cloud),
                ("depth", depth),
                ("motion_enabled", motion_enabled),
                ("move_base_simple/goal", "/move_base_simple/goal"),
                # navi_mode=3 的输入：外部全局规划器发布的路径。
                ("initial_path", "/global_path"),
                # 规划器额外把当前局部轨迹发出来，方便观察/录制。
                ("local_path", "/local_path"),
            ],
        ),
    ]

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
                    ("body_pose", body_pose),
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
                    controller_overrides,
                ],
                remappings=[
                    ("body_pose", body_pose),
                    ("cmd_vel", cmd_vel),
                    ("motion_enabled", motion_enabled),
                ],
            )
        )

    # 可选：自带的参考路径发布器（navi_mode=3 的示例/测试路径）。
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
                    ("body_pose", body_pose),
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
            DeclareLaunchArgument("keypoints_file", default_value=""),
            DeclareLaunchArgument("reference_path_file", default_value=""),
            DeclareLaunchArgument("robot", default_value="a2"),
            DeclareLaunchArgument("init_x", default_value=""),
            DeclareLaunchArgument("init_y", default_value=""),
            DeclareLaunchArgument("init_z", default_value=""),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument("speed_limit", default_value=""),
            DeclareLaunchArgument("final_arrival_policy", default_value=""),
            OpaqueFunction(function=_setup),
        ]
    )
