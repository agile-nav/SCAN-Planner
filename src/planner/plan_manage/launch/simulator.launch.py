# ============================================================================
# 文件：launch/simulator.launch.py —— 仿真环境（造地图 + 模拟传感器）
#
# 【这个文件做的事情】
#   1. 造一张地图：要么程序随机生成(mockamap)，要么加载 PCD 文件(map_generator)
#   2. 启动传感器仿真(pcl_render_node)，从地图里“看”出激光点云或深度图
#   3. 启动可视化(odom_visualization)，在 RViz 里画机器人轨迹
#
# 【注意】真机模式(is_real_world:=true)下，本文件什么都不启动（直接返回空）。
# ============================================================================
"""Native ROS 2 simulation for SCAN-Planner's deterministic regression setup."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 机型档案相关逻辑统一在 robot_profile.py。
from robot_profile import as_bool as _as_bool, load_profile_file, profile_params as _profile_params


def native_sim_time_supported(use_sim_time):
    """Native 仿真没有 /clock 源；只接受 use_sim_time=false。"""
    return not use_sim_time


# 根据参数决定启动哪些仿真节点。
def _setup(context):
    # 真机模式：不需要仿真环境，直接返回空列表，一个节点都不启动。
    if _as_bool(LaunchConfiguration("is_real_world").perform(context)):
        return []

    use_pcd_map = _as_bool(LaunchConfiguration("use_pcd_map").perform(context))
    use_gpu = _as_bool(LaunchConfiguration("use_gpu").perform(context))
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    # 原生仿真栈（mockamap + pcl_render_node + kinematic_sim）没有 /clock
    #   发布者；use_sim_time=true 会让所有 now() 恒 0，轨迹/看门狗不推进。
    #   需要仿真时钟请用 Gazebo/bridge 栈，而不是这个 native simulator。
    if not native_sim_time_supported(use_sim_time):
        raise RuntimeError(
            "native simulator does not publish /clock; "
            "use_sim_time:=true is only supported by the Gazebo/bridge stack"
        )
    log_level = LaunchConfiguration("log_level").perform(context).strip().lower()
    if log_level not in ("debug", "info", "warn", "error", "fatal"):
        raise RuntimeError("log_level must be one of: debug, info, warn, error, fatal")
    pcd_map_file = LaunchConfiguration("pcd_map_file").perform(context)
    sensor_type = LaunchConfiguration("sensor_type").perform(context)
    map_x = float(LaunchConfiguration("map_size_x").perform(context))
    map_y = float(LaunchConfiguration("map_size_y").perform(context))
    map_z = float(LaunchConfiguration("map_size_z").perform(context))
    # 随机地图的障碍数量；自检时可置 0 得到“确定性空地图”
    obstacle_number = int(LaunchConfiguration("obstacle_number").perform(context))
    # 机型档案（可选）：profile 里的 mockamap_node / pcl_render_node /
    # odom_visualization 段可以覆盖 common.yaml 的默认值（含传感器安装位姿）。
    profile_yaml = LaunchConfiguration("profile_yaml").perform(context)
    # 机型档案里既有 robot 元数据，也有各节点覆盖段；不能整份作为 ROS 参数文件
    # 传给节点（顶层 robot: 不是节点名）。这里解析后只取节点自己的 ros__parameters。
    profile = load_profile_file(profile_yaml) if profile_yaml else {}

    def profile_params(node_name):
        return _profile_params(profile, node_name)

    if use_pcd_map and (not pcd_map_file or not os.path.isfile(pcd_map_file)):
        raise RuntimeError(
            "use_pcd_map=true requires pcd_map_file to reference an existing PCD file"
        )

    scan_share = get_package_share_directory("scan_planner")
    common_yaml = os.path.join(scan_share, "config", "common.yaml")
    nodes = []

    def log_args(node_name):
        return ["--ros-args", "--log-level", f"{node_name}:={log_level}"]

    # ---- 地图来源二选一 ----
    #   use_pcd_map=true  ：加载已有的 PCD 点云地图（更接近真实场景）
    #   use_pcd_map=false ：程序随机生成一张地图（默认，方便反复测试）
    if use_pcd_map:
        nodes.append(
            Node(
                package="map_generator",
        # 节点：读取 PCD 文件并把它作为 /map_generator/global_cloud 发布出去。
                executable="map_pub",
                name="map_pub",
                namespace="map_generator",
                output="screen",
                arguments=log_args("map_pub"),
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "file_name": pcd_map_file,
                        "frame_id": "world",
                        "publish_rate": 0.2,
                        "downsample_res": 0.1,
                    }
                ],
            )
        )
    else:
        nodes.append(
            Node(
                package="mockamap",
        # 节点：随机生成地图，再用 remapping 把 mock_map 改名成
        # /map_generator/global_cloud（这样后面两种情况对下游是一样的）。
                executable="mockamap_node",
                name="mockamap_node",
                output="screen",
                arguments=log_args("mockamap_node"),
                parameters=[common_yaml, profile_params("mockamap_node"), {
                    "use_sim_time": use_sim_time,
                    "x_length": int(map_x),
                    "y_length": int(map_y),
                    "z_length": int(map_z),
                    "obstacle_number": obstacle_number,
                }],
                remappings=[("mock_map", "/map_generator/global_cloud")],
            )
        )

    nodes.extend(
        [
            Node(
                package="local_sensing_node",
        # 节点：传感器仿真器。
        #   use_gpu=false → pcl_render_node（CPU 版，默认）
        #   use_gpu=true  → opengl_render_node（GPU 版，需要编译时开 USE_GPU）
        # 它订阅全局地图，输出 /quad_0/cloud 或 /quad_0/depth，供规划器建图。
                executable="opengl_render_node" if use_gpu else "pcl_render_node",
                name="pcl_render_node",
                output="screen",
                arguments=log_args("pcl_render_node"),
                parameters=[common_yaml, profile_params("pcl_render_node"), {
                    "use_sim_time": use_sim_time,
                    "sensor_type": sensor_type,
                    "body_pose_topic": "body_pose",
                    "map.x_size": map_x,
                    "map.y_size": map_y,
                    "map.z_size": map_z,
                    "use_global_map_topic": True,
                    "pcd_map_file": pcd_map_file,
                }],
                remappings=[
                    ("global_map", "/map_generator/global_cloud"),
                    ("body_pose", "/quad_0/body_pose"),
                    ("cloud", "/quad_0/cloud"),
                    ("sensor_cloud", "/quad_0/sensor_cloud"),
                    ("depth", "/quad_0/depth"),
                    ("dyn_cloud", "/quad_0/dyn_cloud"),
                    ("uav_cloud", "/quad_0/uav_cloud"),
                ],
            ),
            Node(
                package="odom_visualization",
        # 节点：把机器人位置/轨迹/速度画到 RViz 里（纯可视化）。
                executable="odom_visualization",
                name="odom_visualization",
                output="screen",
                arguments=log_args("odom_visualization"),
                parameters=[common_yaml, profile_params("odom_visualization"),
                            {"use_sim_time": use_sim_time}],
                remappings=[
                    ("body_pose", "/quad_0/body_pose"),
                    ("pose", "/quad_0/pose"),
                    ("path", "/quad_0/path"),
                    ("velocity", "/quad_0/velocity"),
                    ("trajectory", "/quad_0/trajectory"),
                    ("robot", "/quad_0/robot"),
                    ("height", "/quad_0/height"),
                ],
            ),
        ]
    )
    return nodes


# 声明本文件支持的所有参数，并用 OpaqueFunction 调用 _setup。
def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("is_real_world", default_value="false"),
            DeclareLaunchArgument("sensor_type", default_value="lidar"),
            DeclareLaunchArgument("use_gpu", default_value="false"),
            DeclareLaunchArgument("use_pcd_map", default_value="false"),
            DeclareLaunchArgument("pcd_map_file", default_value=""),
            DeclareLaunchArgument("map_size_x", default_value="40.0"),
            DeclareLaunchArgument("map_size_y", default_value="40.0"),
            DeclareLaunchArgument("map_size_z", default_value="5.0"),
            DeclareLaunchArgument("obstacle_number", default_value="500"),
            DeclareLaunchArgument("profile_yaml", default_value=""),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("log_level", default_value="info"),
            OpaqueFunction(function=_setup),
        ]
    )
