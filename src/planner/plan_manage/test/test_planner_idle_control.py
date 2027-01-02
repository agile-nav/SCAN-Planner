"""空闲状态下的 /mission/control 命令与忽略日志测试。

只启动 scan_planner_node（mode1），测试端扮演外部世界：
  1. 启动后没有任何任务，状态应为 idle；
  2. 依次发送 pause / resume / cancel / 未知命令，都必须被忽略：
     不出现 pause/running/cancel 状态，也不产生任何 B 样条；
  3. 每条被忽略的命令都应输出统一的限频告警：
     event=mission_control_ignored reason=... cmd=...；
  4. idle 状态继续通过心跳上报。

本测试不连接真机，只使用模拟话题。
"""

import json
import os
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rcl_interfaces.msg import Log
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from scan_planner_msgs.msg import Bspline
from std_msgs.msg import String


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
                "fsm.navi_mode": 1,
                "fsm.motion_enabled_default": True,
                "fsm.thresh_no_replan": 100.0,
                "fsm.thresh_replan": 100.0,
            },
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription(
            [
                planner,
                launch_testing.actions.ReadyToTest(),
                launch.actions.TimerAction(
                    period=30.0,
                    actions=[
                        launch.actions.Shutdown(
                            reason="planner idle command test complete"
                        )
                    ],
                ),
            ]
        ),
        {"planner": planner},
    )


class TestPlannerIdleControl(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_idle_commands_ignored_and_logged(self, proc_info, planner):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        node = rclpy.create_node("planner_idle_control_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        control_pub = node.create_publisher(
            String,
            "/mission/control",
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        statuses = []
        bsplines = []
        logs = []
        status_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(String, "/local_planner/status", statuses.append, status_qos)
        node.create_subscription(Bspline, "planning/bspline", bsplines.append, 10)
        rosout_qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Log, "/rosout", logs.append, rosout_qos)

        def pump(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.02)

        def pump_until(predicate, timeout):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.02)
                if predicate():
                    return True
            return predicate()

        def payloads(mark=0):
            out = []
            for msg in statuses[mark:]:
                try:
                    out.append(json.loads(msg.data))
                except Exception:
                    pass
            return out

        def states(mark=0):
            return [
                payload.get("state", "")
                for payload in payloads(mark)
                if payload.get("state")
            ]

        try:
            # 初始状态必须已经发布为 idle。
            self.assertTrue(
                pump_until(lambda: "idle" in states(), 4.0),
                f"planner never reported idle; states={states()}",
            )
            pump(0.4)
            status_mark = len(statuses)
            bspline_mark = len(bsplines)
            log_mark = len(logs)

            cases = [
                ("pause", "no_active_task"),
                ("resume", "no_active_task"),
                ("cancel", "no_active_task"),
                ("not-a-real-command", "unknown_command"),
            ]
            for cmd, reason in cases:
                control_pub.publish(String(data=cmd))
                needle = f"event=mission_control_ignored reason={reason} cmd={cmd}"
                self.assertTrue(
                    pump_until(
                        lambda n=needle: any(n in entry.msg for entry in logs[log_mark:]),
                        3.0,
                    ),
                    f"missing ignored-command log for {cmd}: {needle}",
                )

            pump(0.4)
            new_states = states(status_mark)
            self.assertNotIn(
                "pause", new_states, f"idle pause must be ignored; states={new_states}"
            )
            self.assertNotIn(
                "running", new_states, f"idle resume must be ignored; states={new_states}"
            )
            self.assertNotIn(
                "cancel", new_states, f"idle cancel must be ignored; states={new_states}"
            )
            self.assertEqual(len(bsplines), bspline_mark, "idle commands must not publish trajectories")
            self.assertTrue(
                all(not payload.get("paused", False) for payload in payloads(status_mark)),
                "idle pause must not set paused=true",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
