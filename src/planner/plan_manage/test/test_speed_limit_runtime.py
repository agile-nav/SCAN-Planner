"""fsm.speed_limit 运行时修改的启动测试。

只启动规划器节点（不启动控制器、不接真机）：
  1. 启动时 /planning/speed_limit 等于配置默认值；
  2. 通过参数服务把 fsm.speed_limit 下调，节点无需重启，话题立即变化；
  3. 再下调到另一个合法值，话题再次变化；
  4. 非正值会被参数回调拒绝，旧限速保持不变。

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
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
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
        client = node.create_client(SetParameters, "/scan_planner_node/set_parameters")

        def spin_until(predicate, timeout=8.0):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            return predicate()

        def set_speed(value):
            request = SetParameters.Request()
            request.parameters = [
                Parameter(
                    name="fsm.speed_limit",
                    value=ParameterValue(
                        type=ParameterType.PARAMETER_DOUBLE,
                        double_value=float(value),
                    ),
                )
            ]
            future = client.call_async(request)
            deadline = time.monotonic() + 8.0
            while not future.done() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            self.assertTrue(future.done(), "parameter service call timed out")
            return future.result().results[0]

        self.assertTrue(
            spin_until(lambda: len(speeds) > 0),
            "no initial /planning/speed_limit received",
        )
        self.assertAlmostEqual(speeds[-1].data, 1.0, places=6)
        self.assertTrue(
            spin_until(lambda: client.service_is_ready()),
            "parameter service not available",
        )

        def controller_runtime_limit():
            for msg in reversed(diagnostics):
                try:
                    payload = json.loads(msg.data)
                    return payload.get("runtime_speed_limit")
                except (ValueError, TypeError):
                    continue
            return None

        self.assertTrue(
            spin_until(lambda: controller_runtime_limit() == 1.0),
            "controller did not receive the initial speed limit",
        )

        result = set_speed(0.5)
        self.assertTrue(result.successful, result.reason)
        self.assertTrue(
            spin_until(lambda: len(speeds) > 0 and abs(speeds[-1].data - 0.5) < 1e-6),
            "speed limit topic did not update to 0.5",
        )
        self.assertTrue(
            spin_until(lambda: controller_runtime_limit() == 0.5),
            "controller did not receive the updated 0.5 speed limit",
        )

        result = set_speed(0.8)
        self.assertTrue(result.successful, result.reason)
        self.assertTrue(
            spin_until(lambda: len(speeds) > 0 and abs(speeds[-1].data - 0.8) < 1e-6),
            "speed limit topic did not update to 0.8",
        )
        self.assertTrue(
            spin_until(lambda: controller_runtime_limit() == 0.8),
            "controller did not receive the updated 0.8 speed limit",
        )

        result = set_speed(0.0)
        self.assertFalse(result.successful)
        # 不合法值不应发布新的限速；短暂推进一次执行器，确认仍保持 0.8。
        spin_until(lambda: False, timeout=0.2)
        self.assertAlmostEqual(speeds[-1].data, 0.8, places=6)

        executor.remove_node(node)
        node.destroy_node()
