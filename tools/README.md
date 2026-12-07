# Tools

本目录只保留真机运行/诊断/复盘相关工具。仿真自检工具（`sim_check`、`scenarios`、`ci_sim_check`）已迁移到 `sim` 分支。

## 日志查询与审计

```bash
python3 tools/log_query.py summary            # 默认 $CLOCK_SYNC_ROOT/current/run.log
python3 tools/log_query.py summary run.log
python3 tools/log_query.py rid 42 run.log
python3 tools/log_query.py last-failure run.log
python3 tools/log_query.py export run.log --out run.jsonl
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

脚本会自动生成带 best_effort/transient_local 的 QoS 覆盖，录完打印 `ros2 bag info`。停止用 Ctrl-C。

## 真机录制与离线回放

```bash
# 录制日志 + bag + 参数快照，结束后自动分析并生成失败链摘要
bash tools/clock_sync_test/record_run.sh A_normal --duration 120

# 手动重新分析；省略 run_dir 时使用 ~/clock_sync_runs/current
python3 tools/clock_sync_test/analyze_run.py

# 离线回放楼梯/窄通道几何到 RViz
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
## 运行时诊断

```bash
# 任务状态机迁移（reach / pause_resume / failed）
./tools/run_mission_status_check.sh --check reach

# 参考 TF 新鲜度与断流统计（对齐 fsm.reference_tf_max_age=0.3s）
./tools/run_tf_age_probe.sh 30
```

- `mission_status_check.py`：验证 `/local_planner/status` 的 idle→running→goal_reached→idle、pause/resume、failed 单发语义。
- `clock_sync_test/tf_age_probe.py`：统计 `map→world` TF 的 age 分位、接收 gap。
- `resume_semantics_check.py`：5 个 resume 语义用例（含 TF 缺失/恢复/预算用尽）。
- `ros_env.sh` + `run_*.sh`：自动 source ROS 与工作空间，无需手动 source。

## 场景 → 推荐工具

| 你想知道 | 用什么 |
|---|---|
| 这次为什么没规划出来 | `log_query.py last-failure` |
| 某个 `rid` 的完整链路 | `log_query.py rid <rid>` |
| 失败原因分布/规划耗时 | `log_query.py summary` / `slow` |
| 真机时钟/控制/卡住复盘 | `record_run.sh` → `analyze_run.py` |
| 任务状态机是否正确 | `mission_status_check.py` |
| 参考 TF 是否过旧/断流 | `run_tf_age_probe.sh` |
| 楼梯/窄通道碰撞复盘 | `view_stair_log.py` |
| 这次任务成没成 / 成功率 | `stability_probe.py report` |
| 现场实时健康 | `/local_planner/diagnostics` + `event=health` |

工具自测：

```bash
./tools/selftest_tools.sh
```

## keypoint_recorder

```bash
ros2 run scan_planner keypoint_recorder.py --odom /LIO/odom_vehicle --output keypoints.yaml
```

生成的文件是 ROS 2 参数文件，包含扁平的 `fsm.waypoints: [x0, y0, z0, ...]` 数组。`navi_mode:=2` 时通过 `run.launch.py keypoints_file:=...` 传入。

## astar_bench —— A* 行为基准（不是测试）

```bash
# 默认：corridor_obstacle 地图，沿参考路径分段搜索 20 次
tools/astar_bench/astar_bench.sh

# 横穿带缺口的墙
tools/astar_bench/astar_bench.sh tools/scenarios/corridor_obstacle.pcd crossing 40

# 换地图
tools/astar_bench/astar_bench.sh tools/scenarios/narrow_passage.pcd road 20
```

`tools/scenarios/*.pcd` 仍保留（只保留 PCD 地图数据，场景 YAML 已删除）。输出末尾给出 `expanded` 的 n/中位/均值/p90/最大，不做断言。

## CI

`.github/workflows/ci.yml` 只在手动触发时运行：`docs_audit → log_audit --strict → rosdep → colcon build → colcon test → selftest_tools`。
