"""launch 配置回归：原生仿真时钟 guard 与 RViz 默认插件。

- 原生仿真栈没有 /clock，simulator.launch.py 必须拒绝 use_sim_time=true；
- default.rviz 不能引用未安装的 rviz_tools 插件，否则 RViz 工具加载报错。
"""

import os
import runpy

import pytest

HERE = os.path.dirname(__file__)
LAUNCH_DIR = os.path.abspath(os.path.join(HERE, "..", "launch"))


def load_simulator_launch():
    return runpy.run_path(os.path.join(LAUNCH_DIR, "simulator.launch.py"))


def test_native_simulator_rejects_sim_time():
    module = load_simulator_launch()
    assert module["native_sim_time_supported"](False) is True
    assert module["native_sim_time_supported"](True) is False


def test_rviz_config_has_no_missing_rviz_tools_plugins():
    path = os.path.join(LAUNCH_DIR, "default.rviz")
    with open(path, "r", encoding="utf-8") as handle:
        text = handle.read()
    assert "rviz_tools/" not in text
    # 内置 2D goal 工具仍应保留
    assert "rviz_default_plugins/SetGoal" in text
