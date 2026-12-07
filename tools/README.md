# Tools

## 仿真测试分层

按功能范围运行测试，避免每次跑全部仿真；安全不变量在所有场景都必须通过：

```bash
tools/run_sim_tests.sh safety        # TF/急停/门控/完全封闭走廊
tools/run_sim_tests.sh global_path   # 全局路径策略
tools/run_sim_tests.sh terrain       # 地形速度模式
tools/run_sim_tests.sh z             # z 场景 / 3D A*
tools/run_sim_tests.sh all           # 全部规划器测试
```

脚本只运行单元/启动/仿真测试，不控制真机。

## 日志查询与审计

```bash
python3 tools/log_query.py summary            # 默认 $CLOCK_SYNC_ROOT/current/run.log
python3 tools/log_query.py summary run.log
python3 tools/log_query.py rid 42 run.log
python3 tools/log_query.py last-failure run.log
python3 tools/log_query.py export run.log --out run.jsonl
python3 tools/log_audit.py --strict
```

`log_query.py` 支持 `summary/rid/last-failure/errors/slow/timeline/export`；
`log_audit.py` 检查第一方裸输出、ANSI 转义，已接入 CI。

## 一键原始录包

```bash
# 默认：TF、LIO/定位里程计、点云、RGB、cmd_vel、全局/局部路径、栅格地图
tools/record_raw_bag.sh

# 指定输出/时长；去掉相机或栅格地图
tools/record_raw_bag.sh --out ~/bags/run1 --duration 120
tools/record_raw_bag.sh --no-camera
tools/record_raw_bag.sh --no-grid-map

# 只打印将录制的话题和 QoS
tools/record_raw_bag.sh --list
```

脚本会自动生成带 best_effort/transient_local 的 QoS 覆盖，录完打印
`ros2 bag info`。停止用 Ctrl-C。

## 真机录制与离线回放

```bash
# 录制日志 + bag + 参数快照，结束后自动分析并生成失败链摘要
bash tools/clock_sync_test/record_run.sh A_normal --duration 120

# 手动重新分析；省略 run_dir 时使用 ~/clock_sync_runs/current
python3 tools/clock_sync_test/analyze_run.py

# 离线回放楼梯/窄通道几何到 RViz（不传日志则用最新 scan_planner 日志）
python3 tools/view_stair_log.py
```

详细说明见 [clock_sync_test/README.md](clock_sync_test/README.md)。

## 稳定性验证（成功率）

只读探针 + 离线判分：**不发布任何话题**，真机上只订阅、只写文件；
目标下发、START/B、复位仍由遥控器或 RViz 完成。

本分支是单速版本（没有楼梯地形限速），平地与楼梯共用
`manager.max_vel` / `manager.max_acc`；因此报告不做“地形档位”判定，
`scene` / `terrain` 只是人工场景标签，仅用于分组统计。

```bash
# 1) 起栈（日志可以先 tee 到任意位置，run 结束会复制进本次目录）
ros2 launch scan_planner run.launch.py navi_mode:=3 robot:=a2 \
  sensor_type:=lidar controller_mode:=closed_loop 2>&1 | tee runs/a/run.log

# 2) 一键：新建时间目录 -> 录制 -> Ctrl-C -> 自动判分
python3 tools/stability_probe.py run --dir runs/a --scene corridor --terrain flat
```

每次 `run` 都在 `runs/a/` 下新建一个按时间命名的目录（例如
`runs/a/run_2026-12-02-11-47-48/`），本次所有产物都在里面：

```
run_2026-12-02-11-47-48/
├── status.jsonl
├── diagnostics.jsonl
├── run.log              # 从 tee 位置复制进来（或直接 tee 到这里）
├── per_task.csv
└── summary.md
```

再次录制会新建另一个 `run_<时间>/`，不会覆盖上一次。若先启动 `run`，它会
打印本次目录，把 launch 输出 tee 到该目录的 `run.log` 即可；已经在别处 tee
的话也可以加 `--log <path>`，结束时同样会复制进来。`run.log` 缺失时退化为
仅 status 判分（`truncated` 无法识别）。定时录制用 `--duration 300`。

同一场景连续做多次任务时不必停录制：一次录制里 `task_id` 会递增，
报告按任务统计成功率；换场景时换一个 `--dir`。

输出内容：

- 每任务：`success / failed / error / interrupted`；
- 成功再分 `pure / degraded / truncated`（降级、截断不算严格成功）；
- 汇总：总成功率、严格成功率（pure）、失败原因 Top-N、过程指标中位数。

多个任务可用 `--scenes scenes.csv`（列：`task_id,scene,terrain`）逐任务打标签。
判分逻辑自测（合成数据，不接触真机）：

```bash
python3 tools/stability_probe.py selftest
```

## 场景 → 推荐工具

| 你想知道 | 用什么 |
|---|---|
| 这次为什么没规划出来 | `log_query.py last-failure` |
| 某个 `rid` 的完整链路 | `log_query.py rid <rid>` |
| 失败原因分布/规划耗时 | `log_query.py summary` / `slow` |
| 真机时钟/控制/卡住复盘 | `record_run.sh` → `analyze_run.py` |
| 楼梯/窄通道碰撞复盘 | `view_stair_log.py` |
| 这次任务成没成 / 成功率 | `stability_probe.py report` |
| 现场实时健康 | `/local_planner/diagnostics` + `event=health` |

工具自测：

```bash
./tools/selftest_tools.sh
```

## keypoint_recorder

Build and source the workspace, then run:

```bash
ros2 run scan_planner keypoint_recorder.py --odom /LIO/odom_vehicle --output keypoints.yaml
```

The generated file is a ROS 2 parameter file containing the flat
`fsm.waypoints: [x0, y0, z0, ...]` array. Pass it to `run.launch.py` with
`keypoints_file:=/absolute/path/to/keypoints.yaml` when `navi_mode:=2`.

## sim_check.sh —— 三机型主仿真闭环自检

逐个机型拉起 `run_sim.launch.py navi_mode:=3 robot:=<机型>`，
再用 `sim_check_probe.py` 做闭环检查。

```bash
# 三个机型 + empty_3m（默认）
./tools/sim_check.sh

# 只跑一个（兼容旧用法）
./tools/sim_check.sh go2w

# 10 m 直线空地图（验证 horizon / 长距离局部目标）
./tools/sim_check.sh --scenario straight_10m

# 指定场景和机型
./tools/sim_check.sh --scenario straight_10m a2
./tools/sim_check.sh --scenario straight_10m --robot go2w

# GPU 渲染后端（需先用 -DUSE_GPU=ON 构建）
USE_GPU=true ./tools/sim_check.sh
```

场景文件在 `tools/scenarios/<scenario>.yaml`，由 `tools/scenario_env.py` 转成
shell 参数。当前场景：

- `empty_3m`：3 m 平地短路 + 空地图，快速烟测。
- `straight_10m`：10 m 直线 + 空地图，抓 horizon/地图不匹配和长距离退化。
- `corridor_obstacle`：10 m 直线 + 固定 PCD 横墙，验证绕障；断言与障碍物的
  最小间隙 ≥ `min_clearance`，不允许“直接穿墙也算到达”。
- `narrow_passage`：固定横墙留 0.8 m 窄缝，验证 footprint/膨胀层贴边通过。
- `turning`：L 形路径 + 固定内墙，强制转弯；断言累计路径转向角 ≥ `min_yaw_change`。
- `multi_obstacle`：三个交错固定障碍，验证多次绕行/重规划。

场景 YAML 可配置：`path_file / navi_mode / obstacle_number / use_pcd_map /
pcd_map_file / timeout / min_move / goal_x / goal_y / goal_tol / goal_settle /
obstacle_bbox / obstacle_bboxes / min_clearance / min_yaw_change / map_size_*`。

- `obstacle_bboxes` 是包围盒列表，用于多障碍/窄通道；
- `min_yaw_change` 是累计路径转向角阈值（直线≈0，L 形≈π/2）。

到点后会再观察 `goal_settle` 秒（默认 1 s），避免“刚冲过阈值就退出”。
有 `obstacle_bbox` 时，实际间隙阈值取
`max(min_clearance, 机型圆柱半径 + 0.05 m)`，不会让比机器人半径还小的间隙通过。

检查项：

1. `/robot_description` 的 `<robot name>` 与机型一致；
   A2/Go2 为 12 个腿关节，Go2-W 为 12 腿 + 4 轮（共 16）。
2. TF `world -> base` 存在。
3. 规划器收到 `/planning/bspline`、状态进入 `running`、机器人产生实际位移；
   场景给了 `goal_x/goal_y` 时，还要求最终到终点距离 <= `goal_tol`；
   场景给了 `obstacle_bbox(es)` 时，还要求轨迹与障碍物的最小间隙 >= `min_clearance`；
   场景给了 `min_yaw_change` 时，还要求累计路径转向角达标。
4. `/joint_states` 的腿/轮关节数量符合机型。
5. `/self_inflation` 前后双圆柱的半径/偏移/高度与机型档案一致。

日志：`log/sim_check/<scenario>_<机型>.log`。

注意：

- 运行时需要 `mockamap`、`local_sensing_node`、`pcl_render_node`
  （GPU 模式还需 `opengl_render_node` 和可用的 GL 3.3 上下文）。
- 脚本会 source 本工作区 `install/setup.bash`；如果依赖包在别的
  workspace，也会尝试 `$HOME/nav_ws/install/setup.bash`。
- `empty_3m` 是快速烟测；`straight_10m`/`corridor_obstacle`/
  `narrow_passage`/`turning`/`multi_obstacle` 覆盖长距离、绕障、窄通道和转弯。
- 所有场景仍是**运动学仿真**：不验证轮地接触、打滑、腿支撑等动力学行为。

## astar_bench —— A* 行为基准（不是测试）

在真实障碍地图上反复调用 `AstarSearch`，统计 `expanded` 分布与失败率，
用于**改动前后对比**。它不做任何断言，也不参与 `colcon test`。

```bash
# 默认：corridor_obstacle 地图，沿参考路径分段搜索 20 次
tools/astar_bench/astar_bench.sh

# 横穿带缺口的墙（A* 必须真正扩展大量节点）
tools/astar_bench/astar_bench.sh tools/scenarios/corridor_obstacle.pcd crossing 40

# 换地图
tools/astar_bench/astar_bench.sh tools/scenarios/narrow_passage.pcd road 20
```

首次运行会独立 cmake 构建到 `build/astar_bench/`（不占用 colcon 的包名额、
也不计入测试数量）。输出末尾给出 `expanded` 的 n/中位/均值/p90/最大。

**为什么不做断言**：`expanded` 随地图、起终点和堆的弹出顺序浮动，
写死阈值会导致偶发失败，最后被人注释掉。需要守护时人工比对数字。

参考值（corridor_obstacle.pcd, crossing, n=40）：中位 100、p90 297、最大 362。

## 通用模型 / Gazebo launch

这两个入口在 `scan_planner` 包里（不在 `tools/`），但常和自检一起用：

```bash
# 只看模型：A2 / Go2 / Go2-W 通用，Go2-W 会显示 16 个关节
ros2 launch scan_planner robot_view.launch.py robot:=a2
ros2 launch scan_planner robot_view.launch.py robot:=go2w

# 独立 Gazebo 物理仿真：按机型档案的 gazebo: 段启用
ros2 launch scan_planner robot_gazebo.launch.py robot:=go2
```

支持情况：

| 入口 | A2 | Go2 | Go2-W |
|---|---|---|---|
| `robot_view.launch.py` | ✅ | ✅ | ✅（16 关节） |
| `robot_gazebo.launch.py` | ❌ 按设计不做 | ✅ | ❌ 按设计不做 |

`robot_gazebo` 对没有 `gazebo:` 段的机型会明确报错，不会静默启动空场景。
Gazebo 资产路径由机型档案提供：

```yaml
gazebo:
  world: worlds/empty.sdf
  bridge_config: config/bridge.yaml
  controllers: [joint_state_broadcaster, joint_trajectory_controller]
  spawn_name: go2
  xacro_args: ["use_gazebo:=true"]
```

## 可选 CTest

`sim_check` 默认不挂进 `colcon test`，避免拖慢日常测试。需要时可以显式开启：

```bash
colcon build --symlink-install --cmake-args -DENABLE_SIM_TESTS=ON
colcon test --ctest-args -L sim
```

## CI

`.github/workflows/ci.yml` **只在手动触发时运行**，不会因 push/PR 自动启动。
它做三件事：

1. `rosdep install` + `colcon build`；
2. `colcon test`；
3. `tools/ci_sim_check.sh` 跑 `empty_3m` 烟测。

手动触发（Actions → CI → Run workflow）还会跑完整回归：

```bash
./tools/ci_sim_check.sh --full
```

完整回归包括 `straight_10m / corridor_obstacle / narrow_passage / turning /
multi_obstacle`。仿真日志会作为 CI artifact 上传到 `log/sim_check/*.log`。
