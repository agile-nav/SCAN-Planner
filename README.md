<div align="center">
  <h1>SCAN-Planner ROS 2</h1>
  <h2>面向路线引导四足长程导航的空间碰撞感知局部规划器</h2>
  <a href="https://arxiv.org/abs/2606.19555"><img alt="论文" src="https://img.shields.io/badge/论文-arXiv-b31b1b?logo=arxiv&logoColor=white"/></a>
  <a href="https://www.bilibili.com/video/BV15a7P6UEXb/"><img alt="视频" src="https://img.shields.io/badge/视频-Bilibili-FB7299?logo=bilibili&logoColor=white"/></a>
  <a href="https://wuyi2121.github.io/SCAN-Planner/"><img alt="项目主页" src="https://img.shields.io/badge/项目主页-Website-4A90E2?logo=googlechrome&logoColor=white"/></a>
</div>

SCAN-Planner 是一款面向四足机器人导航的空间碰撞感知局部规划器。本分支是原生 ROS 2 自移植版本，适配 Ubuntu 22.04、ROS 2 Humble、C++17 和 `colcon` 构建系统。

> **本分支（deploy-ros2）只保留真机规划/控制/诊断代码。**
> 共享规划器位于 `common-ros2`；仿真栈位于 `sim-ros2`。
> 真机部署从本分支构建；仿真验证在 `sim-ros2` 上使用 `run_sim.launch.py`。
> 旧 `sim` 分支和 `sim-full-2026-12-01` tag 仅作历史快照保留。

本仓库是 [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的衍生 ROS 2 移植版。核心算法、项目设计与原始研究工作归功于 Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang 和 Tong Qin；ROS 2 适配由本仓库维护者完成，不代表原作者的官方发布或认可。

## 构建

安装 ROS 2 Humble 及包依赖后，在工作空间根目录下执行：

```bash
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to scan_planner \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

本分支不依赖 PCL / OpenCV / OpenGL / GLFW / GLEW / Gazebo：
点云（`sensor_msgs/PointCloud2`）与深度图（`sensor_msgs/Image`）由 `plan_env` 直接解析，
深度图与位姿的时间对齐只用 ROS 2 自带的 `message_filters`。

## 真机启动

```bash
source install/setup.bash
ros2 launch scan_planner run.launch.py \
  navi_mode:=3 robot:=a2 sensor_type:=lidar controller_mode:=closed_loop
```

可选参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `navi_mode` | 3 | 1=RViz 点选目标；2=预设航点；3=订阅外部 `/global_path` |
| `robot` | a2 | a2 / go2 / go2w / none |
| `sensor_type` | lidar | lidar / depth |
| `controller_mode` | closed_loop | closed_loop / open_loop |
| `init_x/init_y/init_z` | 按模式 | 仅 open_loop_controller 使用 |
| `log_level` | info | debug/info/warn/error/fatal |
| `use_sim_time` | false | 使用外部仿真时钟时置 true |

真机话题由机型档案 `config/robots/<机型>.yaml` 的 `robot_topics` 提供，默认按 A2 上实际运行的 LIO/super_lio 约定：

- `body_pose` → `/lio/robo/odom`
- `sensor_pose` → `/lio/imu/odom`
- `cloud` → `/lio/cloud_world`
- `depth` → `/camera/aligned_depth_to_color/image_raw`
- `cmd_vel` → `/cmd_vel`
- `motion_enabled` → `/motion_enabled`

### 导航模式

- `navi_mode:=1`：RViz 的 2D Goal 工具发布 `/move_base_simple/goal`。
- `navi_mode:=2`：按参数文件里的 `fsm.waypoints` 航点序列导航（需 `keypoints_file`）。
- `navi_mode:=3`：订阅 `/global_path`（`nav_msgs/Path`），沿参考路径做局部避障；规划器会通过 TF 把路径换算到 `grid_map.frame_id`（默认 `world`）。

`navi_mode:=3` 的参考系安全阈值：

```yaml
scan_planner_node:
  ros__parameters:
    fsm.reference_tf_max_age: 0.3
    fsm.reference_tf_grace: 0.5
    fsm.reference_tf_jump_horizontal: 0.5
    fsm.reference_tf_jump_vertical: 1.0
    fsm.reference_tf_jump_yaw_deg: 30.0
```

TF 长时间缺失或参考系明显跳变时，规划器会安全停车并请求全局重规划。

### 外部使能 `/motion_enabled`

`/motion_enabled` 只由 FSM 订阅，控制器只执行 `planning/bspline`，不再直接订阅该话题。初始值由 `fsm.motion_enabled_default` 决定，真机默认为 false。

- `false`：FSM 下发静止急停 B 样条并停止规划；保留当前任务的全局/目标/局部上下文，不改变任务状态。`/local_planner/status` 的 `enabled` 字段为 false。
- `true`：解除门控；先处理未使能期间缓存的新路径/新目标，否则对当前任务切回 `GEN_NEW_TRAJ`，从当前 odom 重新规划。
- `/motion_enabled=true` 不会解除 `/mission/control=pause`。
- 禁能只冻结规划与运动，不改变任务控制命令的接收条件：有活动任务时 `pause`、`cancel` 仍生效，暂停中的 `resume` 也会清除暂停并使状态回到 `running`；但主循环仍冻结，直到重新使能才会规划/运动。
- 禁能期间收到的新目标/路径只缓存，不算活动任务；空闲状态下发送的 `pause`/`resume`/`cancel` 仍被忽略，其中 `cancel` 不会清掉尚未接管的缓存目标。重新使能后缓存目标才可能被接管。
- 禁能期间 `state` 仍可能是 `idle`、`running` 或 `pause`，通过 JSON 的 `enabled` 字段区分运动使能；`disabled` 不是该话题的任务状态（仅诊断输出中可能显示）。

手动放开/关闭：

```bash
ros2 topic pub --once /motion_enabled std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /motion_enabled std_msgs/msg/Bool "{data: false}"
```

### 任务控制 `/mission/control`

```bash
ros2 topic pub --once /mission/control std_msgs/msg/String "{data: pause}"
ros2 topic pub --once /mission/control std_msgs/msg/String "{data: resume}"
ros2 topic pub --once /mission/control std_msgs/msg/String "{data: cancel}"
```

`/mission/control` 只由 FSM 订阅。控制器只执行 `planning/bspline` 上的最新轨迹。各命令语义：

命令是否生效只取决于任务状态；处于 `idle`、`error` 或单发状态收尾窗口时全部忽略：

| 当前任务状态 | `pause` | `resume` | `cancel` |
|---|---:|---:|---:|
| `idle` | 忽略 | 忽略 | 忽略 |
| `running` | 接受 | 忽略 | 接受 |
| `pause` | 忽略 | 接受 | 接受 |
| `goal_reached`/`failed`/`cancel` | 忽略 | 忽略 | 忽略 |
| `error` | 忽略 | 忽略 | 忽略 |

- `pause`：仅在存在活动任务且尚未暂停时生效。保留当前任务上下文，FSM 切换到急停状态，并通过急停处理的前半段下发静止急停轨迹；状态上报为 `pause`。
- `resume`：仅在暂停且存在活动任务时生效。解除暂停门控，FSM 切回 `GEN_NEW_TRAJ`，从当前 odom 位置重新规划；状态上报恢复为 `running`。若此时 `/motion_enabled=false`，状态仍会恢复为 `running`，但规划继续冻结到使能恢复。
- `cancel`：仅在存在活动任务（`running` 或 `pause`）时生效；`idle` 等状态下会被忽略。先通过急停前半段下发静止轨迹，再清除当前任务、全局路径、局部轨迹等状态并切到 `WAIT_TARGET`；状态上报一帧 `cancel`，清理完成后立即补发 `idle`。这条停车 B 样条带 `clear_trajectory=true`：控制器收到后不执行该轨迹，而是清除当前轨迹并进入 `no_traj`，等待新轨迹。
- 被忽略的命令不改变状态、不下发停车轨迹，并按命令分支独立限频输出 WARN：
  `[fsm] event=mission_control_ignored reason=<原因> cmd=<命令>`。
  原因包括 `fatal`、`no_active_task`、`already_paused`、`not_paused`、`unknown_command`。

## 日志与排查

`log_level` 控制所有节点日志级别。日志格式统一为 `[模块] event=... rid=... traj_id=... key=value`，`rid` 可把 FSM、A*、优化器的日志串起来。

```bash
python3 tools/log_query.py summary run.log
python3 tools/log_query.py rid 42 run.log
python3 tools/log_query.py last-failure run.log
python3 tools/log_audit.py --strict
```

实时诊断：

```bash
ros2 topic echo /local_planner/status
ros2 topic echo /local_planner/diagnostics
```

`/local_planner/status` 只描述任务生命周期，稳定状态定义如下：

- `idle`：无活动任务，或任务到达/失败/取消并清理完成后的稳定状态；
- `running`：有活动任务，且未暂停、未正常到达完成、未失败、未取消；目标尚未换算到 world 系或参考 TF 暂不可用时仍保持 `running`；
- `pause`：有活动任务且被外部 `/mission/control=pause` 暂停；
- `error`：致命错误终态，必须重启节点。

`goal_reached`、`failed`、`cancel` 是任务结束时的单发事件状态：任务清理完成对应的终态转换时上报一帧，随后立即补发 `idle`；下一个非 `error` 状态不会跳过这个 `idle`。稳定状态按 1Hz 心跳上报，单发事件和紧随其后的 `idle` 不走心跳。能自恢复的故障只体现为 `running` + JSON 的 `problem:true`，不升级为 `failed`。`enabled`、`paused` 是独立字段，`disabled` 不是该话题的任务状态。

实现上，任务状态由 `TaskStatusTracker` 按任务事件维护并排队发布；FSM 切换使用结构化 `FsmTransitionCause`，日志字符串不再作为状态判断依据。任务事件优先于轮询周期，新的目标/路径不能插在单发事件与其 `idle` 之间。`/local_planner/diagnostics` 每秒发布计数器、失败原因分布和规划耗时。

## 配置与机型档案

通用参数集中在 `src/planner/plan_manage/config/common.yaml`。机型相关参数放在 `config/robots/<机型>.yaml`，叠加顺序：

```
common.yaml → config/robots/<机型>.yaml → 命令行/launch 覆盖
```

当前档案：`a2.yaml`、`go2.yaml`、`go2w.yaml`。新增机型：复制 `_template.yaml.example` 为 `<机型>.yaml`，填写 `scan_planner_node`、`closed_loop_controller`、`robot_topics`。

自定义消息：`scan_planner_msgs/msg/Bspline`、`scan_planner_msgs/msg/DataDisp`、`scan_planner_msgs/msg/FinalGoal`、`scan_planner_msgs/msg/GoalArrival`。核心输出话题：`planning/bspline`、`planning/final_goal`、`planning/data_display`、`planning/speed_limit`、`local_path`、`/local_planner/status`、`/local_planner/diagnostics`；控制器返回最终到达确认的话题是 `planning/goal_arrived`。

任务级 `goal_reached` 只由控制器的最终到达判断触发：FSM 通过 `planning/final_goal` 发布当前最终目标（world 系、带 `goal_id`），并在 `planning/bspline` 上用 `final_segment=true` 标记最终段；控制器确认后发布 `GoalArrival(goal_id, traj_id)`，FSM 校验目标仍有效且轨迹号匹配后才进入到达确认；主循环完成清理并经过 `GOAL_DONE` 转换后发布 `goal_reached`，随后立即补发 `idle`。

控制器提供两套到点判据，由 `closed_loop_controller.final_arrival_policy` 选择，均在 `finish_dist`（当前 0.1 m）附近确认：

- `current`：要求 `final_segment` 轨迹执行完成，按最终轨迹末端检查位置，满足即立即确认；
- `legacy_3099824`：保留 3099824 的目标锁存/最终接近逻辑，机器人距最终目标进入 `finish_dist` 即立即将速度置零并确认，不要求速度阈值、1 s 保持时间或最终段轨迹执行完成。

仓库默认配置当前使用 `legacy_3099824`。使用主启动入口时可直接切换，无需改代码：

```bash
ros2 launch scan_planner run.launch.py robot:=a2 navi_mode:=3 final_arrival_policy:=current
```

不传该参数时使用配置文件中的值。FSM 不再用里程计距离/速度自行判到达，也不再为最终确认设置失败超时或 `STUCK_GIVEUP`。

### 地图可视化点云降采样

原来的 `/grid_map/occupancy` 与 `/grid_map/occupancy_inflate` **保持不变**（5cm、20Hz），供已有订阅者继续使用。新增一个只用于显示的降采样话题：

```text
/grid_map/occupancy_inflate_downsampled
```

它把膨胀层按 15cm 大块聚合，每块只发一个质心点，只发外皮，默认 10Hz。规划器的碰撞检测直接读内存中的 5cm 膨胀层，不订阅这个话题，所以新话题只影响显示，不影响规划精度。

默认配置（`src/planner/plan_manage/config/common.yaml`）：

```yaml
grid_map.publish_voxel_size: 0.15   # 每 15cm 大块发一个质心点
grid_map.publish_surface_only: true # 只发外皮，去掉内部点
grid_map.publish_rate: 10.0         # 新话题 10Hz；原话题仍 20Hz
```

- 地图分辨率仍然是 5cm，A*、碰撞检测、膨胀层都不变；
- 新话题的块内只要有一个被占的 5cm 格子，就输出一个点，因此薄墙不会漏；
- 前端订阅 **`/grid_map/occupancy_inflate_downsampled`**，点大小应设为 **0.15m**，与块大小匹配，否则会看到点之间有缝；
- 想让新话题也发 5cm 全量点云：`publish_voxel_size: 0.0` 且 `publish_surface_only: false`；原话题始终不受影响。

## 测试

```bash
colcon test --packages-select scan_planner
colcon test-result --verbose
```

规划器测试覆盖参考路径/参考坐标系、重试退避、轨迹复用、任务状态、目标降级、局部目标、地形限速、机型档案几何等；另有任务状态单测和 launch test 覆盖空闲命令忽略及限频日志、任务事件单发顺序、以及 `/motion_enabled=false` 时 pause/resume/cancel 与缓存目标的行为。所有测试只使用单元测试或模拟话题，不控制真机。

## 仿真验证（sim-ros2）

仿真代码不在此分支。需要仿真验证时：

```bash
git switch sim-ros2
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch scan_planner run_sim.launch.py navi_mode:=3 ...
```

`sim-ros2` 保留完整的 `src/simulator`、机型描述、`robot_view`、`map.pcd` 与仿真自检工具；
`common-ros2` 只保留共享规划器代码。

## 致谢

感谢原项目 [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的作者 Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang 和 Tong Qin 开源其研究成果与实现。本仓库在保留原项目 Apache-2.0 许可证的前提下完成 ROS 2 移植，完整署名见 [NOTICE](NOTICE)。

SCAN-Planner 的实现借鉴了 EGO-Planner、ROG-Map、MARSIM、Mockamap 和 Leg-KILO 的算法思路与开源代码，真实机器人定位方案基于 Elevator-LIO / FAST-LIO2 实现。

## 许可证

本仓库遵循 [Apache License 2.0](LICENSE)。分发或派生本项目时，请保留 [NOTICE](NOTICE) 中的原项目署名与许可证信息。
