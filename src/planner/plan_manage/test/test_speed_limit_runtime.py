"""外部输入话题 /local_planner/set_speed_limit 的启动测试。

只启动规划器和控制器（不接真机）：
  1. 启动时 /planning/speed_limit 等于启动初值；
  2. 向 /local_planner/set_speed_limit 发布 Float64（默认 QoS）后，
     规划器无需重启，输出话题和控制器诊断立即更新；
  3. 再下发另一个合法值，话题和控制器再次更新；
  4. 非正值会被忽略，旧限速保持不变。

【怎么跑】
  colcon test --packages-select scan_planner --ctest-args -R speed_limit_runtime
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
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String


SPEED_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


@pytest.mark.launch_test
def generate_test_description():
    config = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "config", "common.yaml")
    )
    planner = launch_ros.actions.Node(
        package="scan_planner",
        executable="scan_planner_node",
        name="scan_planner_node",
        parameters=[config],
        output="screen",
    )
    controller = launch_ros.actions.Node(
        package="scan_planner",
        executable="closed_loop_controller",
        name="closed_loop_controller",
        parameters=[config],
        output="screen",
    )
    return (
        launch.LaunchDescription(
            [
                planner,
                controller,
                launch_testing.actions.ReadyToTest(),
                launch.actions.TimerAction(
                    period=20.0,
                    actions=[launch.actions.Shutdown(reason="speed limit test complete")],
                ),
            ]
        ),
        {"planner": planner, "controller": controller},
    )


class TestSpeedLimitRuntime(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_speed_limit_changes_without_restart(self, proc_info, planner, controller):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        proc_info.assertWaitForStartup(process=controller, timeout=10)

        node = rclpy.create_node("speed_limit_runtime_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        speeds = []
        node.create_subscription(Float64, "/planning/speed_limit", speeds.append, SPEED_QOS)
        diagnostics = []
        node.create_subscription(
            String, "/closed_loop_controller/diagnostics",
            diagnostics.append, SPEED_QOS,
        )
        # 外部输入话题：std_msgs/Float64，默认 QoS（RELIABLE + VOLATILE）。
        set_speed_pub = node.create_publisher(
            Float64, "/local_planner/set_speed_limit", 10
        )

        def spin_until(predicate, timeout=8.0):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            return predicate()

        def controller_runtime_limit():
            for msg in reversed(diagnostics):
                try:
                    payload = json.loads(msg.data)
                    return payload.get("runtime_speed_limit")
                except (ValueError, TypeError):
                    continue
            return None

        self.assertTrue(
            spin_until(lambda: len(speeds) > 0),
            "no initial /planning/speed_limit received",
        )
        self.assertAlmostEqual(speeds[-1].data, 1.0, places=6)
        self.assertTrue(
            spin_until(lambda: controller_runtime_limit() == 1.0),
            "controller did not receive the initial speed limit",
        )
        self.assertTrue(
            spin_until(lambda: set_speed_pub.get_subscription_count() > 0),
            "/local_planner/set_speed_limit subscriber not discovered",
        )

        set_speed_pub.publish(Float64(data=0.5))
        self.assertTrue(
            spin_until(lambda: len(speeds) > 0 and abs(speeds[-1].data - 0.5) < 1e-6),
            "speed limit topic did not update to 0.5",
        )
        self.assertTrue(
            spin_until(lambda: controller_runtime_limit() == 0.5),
            "controller did not receive the updated 0.5 speed limit",
        )

        set_speed_pub.publish(Float64(data=0.8))
        self.assertTrue(
            spin_until(lambda: len(speeds) > 0 and abs(speeds[-1].data - 0.8) < 1e-6),
            "speed limit topic did not update to 0.8",
        )
        self.assertTrue(
            spin_until(lambda: controller_runtime_limit() == 0.8),
            "controller did not receive the updated 0.8 speed limit",
        )

        set_speed_pub.publish(Float64(data=0.0))
        # 不合法值不应发布新的限速；短暂推进一次执行器，确认仍保持 0.8。
        spin_until(lambda: False, timeout=0.2)
        self.assertAlmostEqual(speeds[-1].data, 0.8, places=6)

        executor.remove_node(node)
        node.destroy_node()
