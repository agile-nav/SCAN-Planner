"""任务状态相关配置默认值的回归测试。

这里只锁 common.yaml 的默认策略，不启动节点：
  - emergency_stop_timeout 默认 30s（2s 超时行为由 test_emergency_stop_timeout.py 覆盖）；
  - max_replan_fail_count 默认合法（>=1，0 没有“不限制”的语义）。
"""

import os

import yaml

CONFIG = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "config", "common.yaml")
)


def planner_params():
    with open(CONFIG, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    return data["scan_planner_node"]["ros__parameters"]


def test_emergency_stop_timeout_default_is_30s():
    assert float(planner_params()["fsm.emergency_stop_timeout"]) == 30.0


def test_max_replan_fail_count_default_is_valid():
    assert int(planner_params()["fsm.max_replan_fail_count"]) >= 1


def test_speed_limit_default_matches_startup_hard_caps():
    with open(CONFIG, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    planner = data["scan_planner_node"]["ros__parameters"]
    controller = data["closed_loop_controller"]["ros__parameters"]
    assert float(planner["manager.max_vel"]) == 1.0
    assert float(planner["optimization.max_vel"]) == 1.0
    assert float(planner["fsm.speed_limit"]) == 1.0
    assert float(controller["max_vx"]) == 1.0
    assert float(planner["manager.max_acc"]) == 1.5
    assert float(planner["optimization.max_acc"]) == 1.5


def test_collision_skip_from_start_default_is_zero():
    params = planner_params()
    assert float(params["fsm.collision_skip_from_start"]) == 0.0


def test_tf_jump_thresholds_are_split_and_positive():
    params = planner_params()
    assert float(params["fsm.reference_tf_jump_horizontal"]) > 0.0
    assert float(params["fsm.reference_tf_jump_vertical"]) > 0.0
    assert float(params["fsm.reference_tf_jump_yaw_deg"]) > 0.0


def test_global_replan_wait_timeout_default_is_positive():
    assert float(planner_params()["fsm.global_replan_wait_timeout"]) > 0.0


def test_gated_goal_resets_previous_mission_overrides():
    """门控期间缓存新目标时必须清掉旧任务的降级/截断标记。

    这是一个源码契约测试：该状态需要“上一任务已降级 + pause + 新目标”
    才能进入，构造完整仿真成本很高；这里锁住 cacheGoalWhileGated() 里的
    resetMissionGoalState() 调用，防止修复被无意删掉。
    """
    source_path = os.path.abspath(
        os.path.join(
            os.path.dirname(__file__), "..", "src", "scan_replan_fsm.cpp"
        )
    )
    with open(source_path, "r", encoding="utf-8") as handle:
        source = handle.read()
    body = source.split("void SCANReplanFSM::cacheGoalWhileGated", 1)[1]
    body = body.split("void SCANReplanFSM::waypointCallback", 1)[0]
    assert "resetMissionGoalState();" in body
