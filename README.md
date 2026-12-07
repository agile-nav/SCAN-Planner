<div align="center">
  <h1>SCAN-Planner ROS 2</h1>
  <h2>面向路线引导四足长程导航的空间碰撞感知局部规划器</h2>
  <a href="https://arxiv.org/abs/2606.19555"><img alt="论文" src="https://img.shields.io/badge/论文-arXiv-b31b1b?logo=arxiv&logoColor=white"/></a>
  <a href="https://www.bilibili.com/video/BV15a7P6UEXb/"><img alt="视频" src="https://img.shields.io/badge/视频-Bilibili-FB7299?logo=bilibili&logoColor=white"/></a>
  <a href="https://wuyi2121.github.io/SCAN-Planner/"><img alt="项目主页" src="https://img.shields.io/badge/项目主页-Website-4A90E2?logo=googlechrome&logoColor=white"/></a>
</div>

<p align="center">
  <img src="assets/images/abstract_real.jpg" width="100%"/>
</p>

SCAN-Planner 是一款面向四足机器人导航的空间碰撞感知局部规划器。本分支是原生 ROS 2 自移植版本，适配 Ubuntu 22.04、ROS 2 Humble、C++17 和 `colcon` 构建系统。

本仓库是 [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的衍生 ROS 2 移植版。核心算法、项目设计与原始研究工作归功于 Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang 和 Tong Qin；ROS 2 适配由本仓库维护者完成，不代表原作者的官方发布或认可。

> **本分支（sim）保留完整仿真。**
> 仿真入口是 `run_sim.launch.py`；`run.launch.py` 只用于真机，并与 `no-sim` 分支保持一致。
> 示例：`ros2 launch scan_planner run_sim.launch.py navi_mode:=3 robot:=go2`

## 构建

安装 ROS 2 Humble 及包依赖后，在工作空间根目录下执行构建：

```bash
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
sudo apt install libarmadillo-dev libglew-dev libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev

colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

本分支不依赖 PCL / OpenCV / OpenGL / GLFW / GLEW / Gazebo：
点云（`sensor_msgs/PointCloud2`）与深度图（`sensor_msgs/Image`）由 `plan_env` 直接解析，
深度图与位姿的时间对齐只用 ROS 2 自带的 `message_filters`。

默认构建 CPU 端本地感知后端，如需构建 OpenGL 后端可执行：

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_GPU=ON
```
仓库不再链接自带的 x86_64 架构 GLFW 动态库，GPU 构建依赖系统安装的 GLFW、GLEW 和 OpenGL 相关包。
GPU 渲染使用 **OpenGL 3.3 core**（内置 shader 也是 `#version 330 core`），不需要 4.6 驱动；
在无 GPU 的机器上可用 Mesa 软件渲染（`LIBGL_ALWAYS_SOFTWARE=1`）验证。

> 空地图（`obstacle_number:=0`）下 GPU 后端不会初始化点云渲染器，但仍会发布
> `sensor_pose`（`/quad_0/lidar_pose`），规划器可以在自由空间中正常工作。
> 需要同时验证 GPU 后端时：
> ```bash
> USE_GPU=true tools/sim_check.sh
> ```

## 快速启动

启动自定义确定性仿真器与规划器：

```bash
source install/setup.bash
ros2 launch scan_planner run_sim.launch.py \
  navi_mode:=1 sensor_type:=lidar \
  controller_mode:=closed_loop use_gpu:=false
```


```bash
source install/setup.bash
ros2 launch scan_planner run_sim.launch.py \
  navi_mode:=1 sensor_type:=lidar \
  controller_mode:=closed_loop use_gpu:=false \
  use_pcd_map:=true pcd_map_file:=/home/xiaoqi_wen/Desktop/scan/SCAN-Planner/map.pcd
```



在另一个终端启动 RViz2：

```bash
source install/setup.bash
ros2 launch scan_planner rviz.launch.py
```

RViz2 配置已适配 ROS 2 Humble：Go2 的 RobotModel 使用现有的 `meshes/base.dae`，Sliding Map Bounds 订阅 `/grid_map/sliding_map_bbox`，Goal 订阅 `/goal_point`。



导航模式说明：
- `navi_mode:=1`：使用 RViz2 的 2D 目标点工具选择导航目标
- `navi_mode:=2`：按照 ROS 2 参数文件中预设的 `fsm.waypoints` 路径点序列导航
- `navi_mode:=3`：订阅 `/global_path` 话题（`nav_msgs/msg/Path`）获取一条全局参考路径，并沿它在局部范围内避障

`navi_mode:=3` 的参考路径可以带自己的坐标系（例如 `map`）：规划器会通过 TF 把它换算到建图坐标系（`grid_map.frame_id`，默认 `world`）。换算所需的 TF 长时间缺失、或参考系发生明显跳变（定位修正）时，规划器会安全停机并触发重规划，相关阈值见 `fsm.reference_tf_*` 参数。该模式下规划器还会把当前局部轨迹发布到 `/local_path` 话题，便于观察或录制。

控制器模式分为 `open_loop`（开环）和 `closed_loop`（闭环）两种。仿真入口 `run_sim.launch.py` 的核心启动参数包括：`navi_mode`、`sensor_type`、`controller_mode`、`use_gpu`、`use_pcd_map`、`pcd_map_file`、`reference_path_file`、`auto_enable`（默认自动放开 `/motion_enabled`）和 `obstacle_number`（随机地图障碍数量，默认 500；自检用 0 得到确定性空地图）。

当 `use_pcd_map:=true` 时，必须提供已有的 PCD 点云地图文件：

```bash
ros2 launch scan_planner run_sim.launch.py \
  use_pcd_map:=true pcd_map_file:=/absolute/path/to/map.pcd
```

`navi_mode:=3` 可以用自带的示例发布器快速试跑（航点写在 `config/reference_path.map.yaml`，坐标系为 `world`）。传入 `reference_path_file` 后，启动文件会额外拉起 `reference_path_publisher`，等里程计就绪后把这条路径发到全局路径话题上：

```bash
ros2 launch scan_planner run_sim.launch.py \
  navi_mode:=3 \
  reference_path_file:=$(ros2 pkg prefix scan_planner)/share/scan_planner/config/reference_path.map.yaml
```

`reference_path_file` 只在 `navi_mode:=3` 下可用，且必须指向一个已存在的 ROS 2 参数文件。实机上通常不需要它——外部全局规划器会自行发布 `/global_path`。

实际硬件部署时，激光惯导里程计（LIO）、相机和宇树（Unitree）驱动均为外部依赖。启动参数与话题名等“机型相关”的内容由机型档案提供（见下方「机型档案」一节）：默认的真机档案按 A2 上实际运行的 LIO 话题名把规划器输入映射到 `/lio/robo/odom`、`/lio/imu/odom`、`/lio/cloud_world`，以及 RealSense 对齐深度图话题 `/camera/aligned_depth_to_color/image_raw`；该 LIO 的点云已在世界系下，因此不再做外参变换。

初始位置默认值按导航模式区分：`navi_mode:=1` 为 `(-19.0, 1.0, 0.25)`，其余模式为 `(-5.5, 5.5, 0.5)`（机型档案里可用 `init` 覆盖）；显式传入 `init_x` / `init_y` / `init_z` 时以下传值为准。


## 日志与排查

启动参数 `log_level` 控制所有节点的日志级别（`debug` / `info` / `warn` / `error` / `fatal`，默认 `info`）：

```bash
# 现场运行：只保留主线事件
ros2 launch scan_planner run.launch.py log_level:=info

# 排查问题：打开每次重规划、A* 分段、时钟诊断等明细
ros2 launch scan_planner run.launch.py log_level:=debug
```

日志格式统一为 `[模块] event=... rid=... traj_id=... key=value`。`rid` 是本次重规划的关联号，可把 FSM、A*、优化器的日志串起来。完整字段与级别约定见 [docs/日志规范.md](docs/日志规范.md)。

ROS 日志默认在 `~/.ros/log/`；可用 `ROS_LOG_DIR` 指定目录：

```bash
ROS_LOG_DIR=~/runs/2026-11-22 ros2 launch scan_planner run.launch.py log_level:=debug
```

持续录包/回归时，`tools/clock_sync_test/record_run.sh` 会自动使用 `log_level:=debug`，并把 ROS 日志归档到本次 run 的 `roslog/` 目录。

提交前可运行静态检查，确保没有新增裸 `cout/cerr/printf` 或 ANSI 转义：

```bash
python3 tools/log_audit.py --strict
```

查询/统计日志：

```bash
python3 tools/log_query.py summary run.log
python3 tools/log_query.py rid 42 run.log
python3 tools/log_query.py last-failure run.log
python3 tools/log_query.py errors run.log
python3 tools/log_query.py slow run.log
python3 tools/log_query.py timeline run.log
python3 tools/log_query.py export run.log --out run.jsonl
```

实时诊断：

```bash
ros2 topic echo /local_planner/status
ros2 topic echo /local_planner/diagnostics
```

`/local_planner/status` 面向任务状态；`/local_planner/diagnostics` 每秒发布计数器、失败原因分布和规划耗时，适合 rqt/仪表盘。节点每 10 秒还会打印一条 `[sys] event=health` 摘要，退出时打印 `[sys] event=shutdown_summary`。

## 配置与接口

规划器、控制器和仿真器的**通用参数**集中在：
- `src/planner/plan_manage/config/common.yaml`（按节点分节，所有机型共用）

**平地/楼梯双速度**：`fsm.terrain_speed_enable` 打开后，规划器沿全局参考路径
前方 `fsm.stair_lookahead` 米采样，按坡度/相邻高差在 `fsm.speed_flat` 和
`fsm.speed_stair` 之间切换；限速同时写入规划器、优化器、控制器和运动学仿真，
并通过 `planning/speed_limit`（`std_msgs/Float64`）发布。参数与判定细节见
[`docs/地形自适应速度方案.md`](docs/地形自适应速度方案.md)。

### 机型档案（多机器人切换）

与具体机器人 / 场地相关的内容**不写进通用默认**，而是放在机型档案里：`src/planner/plan_manage/config/robots/<机型>.yaml`。

档案只写“要覆盖的项”（不用复制整份 `common.yaml`），启动时按 **`common.yaml` → 机型档案 → 命令行参数** 的顺序叠加（后者覆盖前者）。档案里主要有三部分：

- `robot`：机型元数据（描述包、模型文件、xacro 参数、根节点）
- `scan_planner_node` / `closed_loop_controller` / `quadruped_kinematic_sim`：各节点的参数覆盖
- `robot_topics`：不是节点参数，由启动文件读取，用来生成真机话题重映射与初始位置

新增机型：复制 `config/robots/_template.yaml.example` 为 `<机型>.yaml`，按注释填写。模板后缀是 `.yaml.example`，不会被 `robot:=` 误选；字段分类和最小必填项见 `config/robots/README.md`。

```bash
# 用 A2 档案（真机默认就是它，不写 robot:= 也一样）
ros2 launch scan_planner run.launch.py robot:=a2

# 换成 Go2 / Go2-W
ros2 launch scan_planner run.launch.py robot:=go2
ros2 launch scan_planner run.launch.py robot:=go2w

# 不叠加任何档案，纯用通用默认（仿真常用）
ros2 launch scan_planner run_sim.launch.py robot:=none navi_mode:=1
```

当前仓库自带三份档案。Go2 / Go2-W 的碰撞几何按**两圆并集 == 站立投影矩形**换算
（`offset = L/4`、`radius = hypot(L/4, W/2)`）；**A2 采用实机调试定稿值**，不再按官方尺寸换算：

| 档案 | 官方站立 L×W×H | offset / radius | z_up / z_down | body_height |
|---|---|---|---|---|
| `a2.yaml` | 0.82 × 0.44 × 0.57 m（最大台阶 0.30） | **0.18 / 0.25**（实机定稿） | **0.1 / 0.1** | 0.0（实机实测口径） |
| `go2.yaml` | 0.70 × 0.31 × 0.40 m | 0.175 / **0.234** | 沿用通用默认 | 0.40 |
| `go2w.yaml` | 0.70 × 0.43 × 0.50 m | 0.175 / **0.277** | 沿用通用默认 | 0.50 |

> A2 的 `0.25 / 0.18` 是实机反复调试后的值：比按 0.82×0.44 换算出的 `0.301 / 0.205`
> 更小，四角不再完全覆盖，但能显著减少“贴墙/过窄通道”误报。修改这几个值后需**重启节点**
> （膨胀偏移表在 `initMap()` 里构建）。
>
> `go2 / go2w` 的 `z_up / z_down` 需要「实测传感器离地高度 h_c + 官方台阶指标」才能定，
> 在拿到之前沿用通用默认（0.1 / 0.4）。

不显式指定 `robot:=` 时的规则：**默认用 `a2` 档案；`robot:=none` 表示不叠加任何档案**。

### 机型 × 需要配什么

加新机型照着这张表配齐即可（不用改规划/控制代码，模型也由档案的 `robot` 段驱动）：

| 要配的东西 | A2 | Go2 | Go2-W |
|---|---|---|---|
| 机型档案 | `config/robots/a2.yaml` | `go2.yaml` | `go2w.yaml` |
| 描述包 | `a2_description` | `go2_description` | `go2w_description`（Unitree 官方 URDF） |
| 模型文件 | `urdf/a2.urdf` | `xacro/robot.xacro` | `urdf/go2w_description.urdf` |
| URDF 根节点 | `base` | `base` | `base` |
| 机型元数据 `robot`（描述包/模型/xacro 参数） | ✅ | ✅ | ✅ |
| 腿部关节命名 | `FL/FR/RL/RR_hip/thigh/calf_joint` | 同左 | 同左 |
| 碰撞 offset / radius | 0.18 / 0.25 | 0.175 / 0.234 | 0.175 / 0.277 |
| 竖直膨胀 z_up / z_down | 0.1 / 0.1 | 通用默认 | 通用默认 |
| 话题 `robot_topics` | 真机 super_lio 实测 | 已预留 cmd_vel/motion_enabled/depth，按实际驱动栈核对 | 同左 |
| 传感器外参 `grid_map.*_extrinsic_*` | common 默认 | 按实际安装覆盖 | 按实际安装覆盖 |
| 深度内参 `grid_map.fx/fy/cx/cy` | 档案内 RealSense | 档案内 RealSense（按实际相机核对） | 同左 |
| 仿真安装位姿 `pcl_render_node.sensor_mount_*` | common 默认 | 按实际安装覆盖 | 按实际安装覆盖 |

### 仿真自检清单（三机型各跑一次）

推荐直接跑闭环自检脚本（自动拉起 `navi_mode:=3` 的仿真栈，用 3 m 平地短路 + 空地图，
检查模型身份、TF、规划闭环、关节动画、`self_inflation` 半径/偏移/高度）：

```bash
tools/sim_check.sh            # a2 / go2 / go2w 全跑
tools/sim_check.sh go2        # 只跑一个
```

也可以按下面的清单手动看：

| # | 检查项 | 怎么看 |
|---|---|---|
| ① | 模型显示 | RViz 里能看到该机型外形（`robot_description` 生成成功、无 xacro 报错） |
| ② | TF `world -> base` | `ros2 run tf2_ros tf2_echo world base`（由 `quadruped_kinematic_sim` 广播；模型根节点必须是 `base`） |
| ③ | 跟速度走 | `ros2 topic pub -r 10 /cmd_vel ...` 后 base 位置会动 |
| ④ | 腿部动画 + 碰撞模型 | `/joint_states` 有 12 个腿关节；Go2-W 另含 4 个轮关节（共 16）；`/self_inflation` 两个双圆柱可见 |

> ⚠️ **仿真默认不叠加任何档案**，跑的是通用默认参数（radius 0.25 / offset 0.18 / z 0.1 / 0.4）。
> 要在仿真里验证某机型的碰撞模型，必须显式带上档案：
> ```bash
> ros2 launch scan_planner run_sim.launch.py navi_mode:=1 robot:=a2
> ```
> 注意：改变膨胀半径/偏移后需**重启节点**才生效（膨胀偏移表在 `initMap()` 里构建）。

> **关于 `/motion_enabled`**：规划器和控制器默认要求外部使能（真机=遥控器 START / 按 B）。
> 仿真没有这个遥控器，`run_sim.launch.py` 的 `auto_enable:=true`（默认）会在仿真下自动放开；
> 真机始终需要外部发布 `/motion_enabled=true` 才会规划、才会发 `/cmd_vel`。
> 需要手动控制时：
> ```bash
> ros2 topic pub --once /motion_enabled std_msgs/msg/Bool "{data: true}"
> ```

新增机型只需复制一份档案（例如 `go2.yaml`）与一个描述包，改掉数值、`robot_topics`
和 `robot` 元数据（描述包/模型文件），启动时换成 `robot:=<机型>`。档案名不存在时
启动会直接报错并列出当前可用的档案。


ROS 2 参数名称使用点号分隔，例如 `grid_map.resolution`。预设路径点是由 xyz 三元组组成的浮点数组：

```yaml
scan_planner_node:
  ros__parameters:
    fsm.navi_mode: 2
    fsm.waypoints: [0.0, 0.0, 0.3, 5.0, 1.0, 0.3]
```

自定义消息类型为 `scan_planner_msgs/msg/Bspline` 和 `scan_planner_msgs/msg/DataDisp`。规划器相关话题均为相对话题，支持重映射，核心输出话题包括 `planning/bspline`、`planning/data_display`、`planning/go2_execution_frozen`、`planning/speed_limit` 和 `local_path`。`navi_mode:=3` 的输入话题为 `initial_path`，`run.launch.py` 默认把它重映射为 `/global_path`。

`navi_mode:=3` 额外的参考坐标系与安全阈值参数：

```yaml
scan_planner_node:
  ros__parameters:
    # 允许的最大 TF 年龄(秒)：比这更旧的变换认为不可用
    fsm.reference_tf_max_age: 0.3
    # 宽限时间(秒)：TF 连续拿不到超过这么久就急停
    fsm.reference_tf_grace: 0.5
    # 判定“参考系跳变”的平移阈值(米)
    fsm.reference_tf_jump_translation: 0.2
    # 判定“参考系跳变”的偏航阈值(度)
    fsm.reference_tf_jump_yaw_deg: 5.0
```

关键点记录器现在是原生的 `rclpy` 可执行程序：

```bash
ros2 run scan_planner keypoint_recorder.py --output keypoints.yaml
```

### 地图可视化点云降采样

原来的 `/grid_map/occupancy` 与 `/grid_map/occupancy_inflate` **保持不变**（5cm、20Hz），供已有订阅者继续使用。新增一个只用于显示的降采样话题：

```text
/grid_map/occupancy_inflate_downsampled
```

它把膨胀层按 10cm 大块聚合，每块只发一个质心点，只发外皮，默认 20Hz。规划器的碰撞检测直接读内存中的 5cm 膨胀层，不订阅这个话题，所以新话题只影响显示，不影响规划精度。

默认配置（`src/planner/plan_manage/config/common.yaml`）：

```yaml
grid_map.publish_voxel_size: 0.10   # 每 10cm 大块发一个质心点
grid_map.publish_surface_only: true # 只发外皮，去掉内部点
grid_map.publish_rate: 20.0         # 新话题 20Hz；原话题仍 20Hz
```

- 地图分辨率仍然是 5cm，A*、碰撞检测、膨胀层都不变；
- 新话题的块内只要有一个被占的 5cm 格子，就输出一个点，因此薄墙不会漏；
- 前端订阅 **`/grid_map/occupancy_inflate_downsampled`**，点大小应设为 **0.10m**，与块大小匹配，否则会看到点之间有缝；
- 想让新话题也发 5cm 全量点云：`publish_voxel_size: 0.0` 且 `publish_surface_only: false`；原话题始终不受影响。

## 测试

构建后可以运行测试。参考路径 / 参考坐标系相关的单元测试与启动测试位于 `src/planner/plan_manage/test/`，用标签过滤只跑这一组：

```bash
colcon test --packages-select scan_planner --ctest-args -R reference
colcon test-result --verbose
```

注意其中的启动测试（`test_dynamic_reference_tf_launch.py`、`test_reference_path_publisher_launch.py`）依赖实时性，机器负载较高时可能出现偶发失败；空载重跑即可确认。

## Gazebo Fortress / Go2 仿真

Go2 四足机器人物理模型基于 Gazebo Fortress、`ros_gz_sim` 和 `gz_ros2_control` 构建，对外提供 12 关节的 `joint_trajectory_controller`、`/joint_states` 话题、IMU 数据、四个足端接触力话题以及 `/clock` 时钟话题：

```bash
ros2 launch scan_planner robot_gazebo.launch.py robot:=go2
```

`robot_gazebo` 只支持 Go2；A2 和 Go2-W 按设计不提供 Gazebo 物理仿真（主仿真仍可用）。

如需在不启动物理仿真时查看模型，可运行：

```bash
ros2 launch scan_planner robot_view.launch.py robot:=go2
```
旧版 Gazebo Classic 的轨迹/力可视化插件、外力插件以及宇树 ROS 1 专用插件已不在本 ROS 2 仿真版本中提供。


## 致谢

首先感谢原项目 [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的作者 Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang 和 Tong Qin 开源其研究成果与实现。本仓库在保留原项目 Apache-2.0 许可证的前提下完成 ROS 2 移植，完整署名见 [NOTICE](NOTICE)。

SCAN-Planner 的实现借鉴了 EGO-Planner、ROG-Map、MARSIM、Mockamap 和 Leg-KILO 的算法思路与开源代码，真实机器人定位方案基于 Elevator-LIO / FAST-LIO2 实现。

## 许可证

本仓库遵循 [Apache License 2.0](LICENSE)。分发或派生本项目时，请保留 [NOTICE](NOTICE) 中的原项目署名与许可证信息。
