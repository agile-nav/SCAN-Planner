"""任务状态相关配置默认值的回归测试。

这里只锁 common.yaml 的默认策略，不启动节点：
  - emergency_stop_timeout 默认 30s（2s 超时行为由 test_emergency_stop_timeout.py 覆盖）；
  - max_replan_fail_count 保持原始仓库的 1000 次兜底。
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


def test_max_replan_fail_count_keeps_original_1000():
    assert int(planner_params()["fsm.max_replan_fail_count"]) == 1000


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


def test_final_arrival_contract_is_owned_by_controller():
    """任务到点只走 FinalGoal/GoalArrival 契约，FSM 不再保留旧的里程计阈值。"""
    with open(CONFIG, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    planner = data["scan_planner_node"]["ros__parameters"]
    controller = data["closed_loop_controller"]["ros__parameters"]
    assert float(planner["fsm.resume_goal_tol"]) >= 0.0
    # 旧物理到达判据已迁出 FSM
    for removed in (
        "fsm.status_goal_tol",
        "fsm.status_goal_tol_exit",
        "fsm.status_speed_tol",
        "fsm.status_speed_tol_exit",
        "fsm.status_stop_debounce",
        "fsm.close_to_goal_wait_timeout",
        "fsm.final_arrival_timeout",
    ):
        assert removed not in planner
    assert controller["final_arrival_policy"] == "legacy_3099824"
    assert controller["final_arrival_policy"] in ("current", "legacy_3099824")
    assert float(controller["finish_dist"]) == 0.1
    assert float(controller["final_approach_radius"]) > float(controller["finish_dist"])
    # 两种到点判据都不再有保持时间或瞬时速度阈值；FSM 也不再有确认超时。
    assert "final_hold_time" not in controller
    assert "final_speed_tolerance" not in controller
    assert "final_settle_time" not in controller


def test_global_path_timing_default_is_disabled():
    """全局路径构建计时日志默认关闭，避免正常运行刷屏。"""
    params = planner_params()
    assert params["fsm.global_path_timing_enable"] is False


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


def test_motion_enabled_is_owned_by_fsm():
    """外部使能话题只由 FSM 消费，控制器不再保有订阅/参数/门控状态。"""
    with open(CONFIG, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    planner = data["scan_planner_node"]["ros__parameters"]
    controller = data["closed_loop_controller"]["ros__parameters"]
    assert planner["fsm.motion_enabled_default"] is False
    assert "motion_enabled_default" not in controller

    tests_dir = os.path.dirname(__file__)
    controller_source_path = os.path.abspath(
        os.path.join(
            tests_dir, "..", "src", "closed_loop_controller.cpp"
        )
    )
    with open(controller_source_path, "r", encoding="utf-8") as handle:
        controller_source = handle.read()
    for removed in (
        "motion_enabled_default",
        "motion_enabled_sub_",
        "motion_enabled_",
    ):
        assert removed not in controller_source
