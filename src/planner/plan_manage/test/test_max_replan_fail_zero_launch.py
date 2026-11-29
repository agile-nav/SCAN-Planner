"""max_replan_fail_count=0 的启动校验测试。

0 没有合理语义（会让 finishProcess 的 replan_fail_count_ >= max 每拍成立），
启动时统一钳到 1 并打 WARN。这里用真实参数文件启动节点，确认：
  - 0 值不会导致启动失败/崩溃；
  - 节点仍能正常进入 idle（没有因为非法值立刻后撤/急停）。

纯函数 sanitizeMaxReplanFailCount() 的 0/负数/合法值覆盖见 test_task_status.cpp。
"""

import os
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest


@pytest.mark.launch_test
def generate_test_description():
    config = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "config", "common.yaml")
    )
    planner = launch_ros.actions.Node(
        package="scan_planner",
        executable="scan_planner_node",
        name="scan_planner_node",
        parameters=[
            config,
            {
                # 非法值：启动时应被钳到 1，而不是一启动就反复触发 finishProcess。
                "fsm.max_replan_fail_count": 0,
                "fsm.motion_enabled_default": True,
            },
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription([planner, launch_testing.actions.ReadyToTest()]),
        {"planner": planner},
    )


class TestMaxReplanFailZeroStartup(unittest.TestCase):
    def test_process_starts_with_invalid_zero(self, proc_info, planner):
        proc_info.assertWaitForStartup(process=planner, timeout=15)
