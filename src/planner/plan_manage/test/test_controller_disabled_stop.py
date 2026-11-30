"""失能期间闭环控制器必须发零速（安全回归）。

【测什么】
  只启动 closed_loop_controller，不喂轨迹/里程计；运动使能初始为 false。
  旧实现进入 !motion_enabled_ 分支后直接 return，不下发 /cmd_vel，
  底盘会保持最后一条非零速度；修复后应持续发全零 Twist。

【怎么跑】
  colcon test --packages-select scan_planner --ctest-args -R controller_disabled
"""

import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor


@pytest.mark.launch_test
def generate_test_description():
    controller = launch_ros.actions.Node(
        package="scan_planner",
        executable="closed_loop_controller",
        name="closed_loop_controller",
        parameters=[{"motion_enabled_default": False}],
        output="screen",
    )
    return (
        launch.LaunchDescription(
            [
                controller,
                launch_testing.actions.ReadyToTest(),
                launch.actions.TimerAction(
                    period=5.0,
                    actions=[launch.actions.Shutdown(reason="controller stop test complete")],
                ),
            ]
        ),
        {"controller": controller},
    )


class TestControllerDisabledStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_disabled_controller_publishes_zero_velocity(self, proc_info, controller):
        proc_info.assertWaitForStartup(process=controller, timeout=10)
        node = rclpy.create_node("controller_disabled_stop_test", context=self.context)
        received = []
        node.create_subscription(Twist, "cmd_vel", received.append, 20)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)
        try:
            # 控制器 10ms 一次；给足 DDS 发现和若干控制周期。
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            self.assertTrue(received, "disabled controller published no /cmd_vel")
            self.assertTrue(
                any(
                    abs(msg.linear.x) < 1e-9
                    and abs(msg.linear.y) < 1e-9
                    and abs(msg.linear.z) < 1e-9
                    and abs(msg.angular.x) < 1e-9
                    and abs(msg.angular.y) < 1e-9
                    and abs(msg.angular.z) < 1e-9
                    for msg in received
                ),
                "disabled controller did not publish an all-zero stop command",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
