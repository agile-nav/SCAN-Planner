"""任务状态相关配置默认值的回归测试。

这里只锁 common.yaml 的默认策略，不启动节点：
  - emergency_stop_timeout 默认 30s（2s 超时行为由 test_emergency_stop_timeout.py 覆盖）；
  - max_replan_fail_count 默认合法（>=1，0 没有“不限制”的语义）。
"""

import os

import pytest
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


def test_mode3_initial_priority_defaults_and_values():
    params = planner_params()
    if "fsm.mode3_initial_priority" not in params:
        pytest.skip("global path policy v2 not present on this branch")
    assert params["fsm.mode3_initial_priority"] in (
        "external_poly_local", "external_local_poly"
    )
    assert params["fsm.reuse_previous_traj"] is True
    assert params["fsm.local_poly_fallback"] is True


def test_degrade_external_defaults():
    params = planner_params()
    if "fsm.degrade_external_enable" not in params:
        pytest.skip("external degrade policy not present on this branch")
    assert params["fsm.degrade_external_enable"] is True
    assert int(params["fsm.degrade_external_max_attempts"]) >= 1
    assert int(params["fsm.degrade_original_attempts"]) >= 1
    assert float(params["fsm.degrade_external_timeout"]) > 0.0
    assert float(params["fsm.degrade_endpoint_tolerance"]) > 0.0
    assert params["fsm.degrade_request_original_first"] is True


def test_degrade_wait_uses_explicit_phase():
    source_path = os.path.abspath(
        os.path.join(
            os.path.dirname(__file__), "..", "src", "scan_replan_fsm.cpp"
        )
    )
    with open(source_path, "r", encoding="utf-8") as handle:
        source = handle.read()
    if "GlobalWaitKind" not in source:
        pytest.skip("external degrade wait state machine not present on this branch")
    assert "GlobalWaitKind" in source
    assert "DegradePhase" in source
    assert "RequestOriginal" in source
    assert "RequestDegraded" in source
    assert "LocalRebuild" in source
    assert "Truncate" in source
