# config/robots —— 机型档案

每个机型一个 `<机型>.yaml`，只写“与通用默认不同的项”。启动时叠加顺序：

```
config/common.yaml  ->  config/robots/<机型>.yaml  ->  命令行/launch 覆盖
```

## 现有档案

| 文件 | 说明 |
|---|---|
| `a2.yaml` | A2，实机碰撞口径 0.25 / 0.18 |
| `go2.yaml` | Go2，官方站立尺寸换算 |
| `go2w.yaml` | Go2-W，官方站立尺寸换算（12 腿 + 4 轮） |
| `_template.yaml.example` | 新增机型模板，**不会**出现在 `robot:=` 可选项里 |

## 新增机型

```bash
cd src/planner/plan_manage/config/robots
cp _template.yaml.example myrobot.yaml
# 编辑 myrobot.yaml：scan_planner_node / closed_loop_controller / robot_topics 至少填齐
```

校验：

```bash
colcon test --packages-select scan_planner --ctest-args -R robot_profiles
ros2 launch scan_planner run.launch.py robot:=myrobot navi_mode:=3
```

## 字段分类

| 字段 | 是否需要 | 说明 |
|---|---|---|
| `scan_planner_node` 的几何/速度/视野/传感器参数 | 需要 | 规划器与碰撞都依赖 |
| `closed_loop_controller` | 需要 | 速度/转向上限 |
| `robot_topics` | 真机需要 | 话题映射；不写则用 `run.launch.py` 的默认值 |
| `robot` / 模型 / `gazebo` / `pcl_render_node` / `quadruped_*` | 不需要 | 这些是仿真/模型资产，已迁移到 `sim` 分支 |

## 最小必填项

- `fsm.planning_horizon`、`grid_map.double_cylinder_radius/offset`、
  `grid_map.body_height`、`grid_map.self_filter_radius`、
  `grid_map.obstacles_inflation_z_up/z_down`；
- 真机再加 `robot_topics` 的 `body_pose/sensor_pose/cloud/depth/cmd_vel/motion_enabled`。

没有实机数据时，不要把猜测值写成“已验证”；在注释里标 `TODO(实测)`。
