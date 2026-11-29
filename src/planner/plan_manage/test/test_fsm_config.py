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
