"""失能期间闭环控制器必须发零速（安全回归）。

【测什么】
  只启动 closed_loop_controller，不喂轨迹/里程计；运动使能初始为 false。
  1. 旧实现进入 !motion_enabled_ 分支后直接 return，不下发 /cmd_vel，
     底盘会保持最后一条非零速度；修复后应持续发全零 Twist。
  2. 新增的 1Hz 诊断话题在无轨迹/未使能时也必须持续发布：
     motion_disabled -> 发布 /motion_enabled=true -> no_traj。
     这是“控制器日志/诊断链路”的集成回归，不改变控制行为。

【怎么跑】
  colcon test --packages-select scan_planner --ctest-args -R controller_disabled
"""

import json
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String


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
                    period=12.0,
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

    def test_disabled_controller_stop_and_diagnostics(self, proc_info, controller):
        proc_info.assertWaitForStartup(process=controller, timeout=10)
        node = rclpy.create_node("controller_disabled_stop_test", context=self.context)
        cmd_received = []
        diag_received = []
        node.create_subscription(Twist, "cmd_vel", cmd_received.append, 20)
        # 与控制器发布端保持同一 QoS：reliable + transient_local。
        diag_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            String, "/closed_loop_controller/diagnostics", diag_received.append, diag_qos
        )
        motion_pub = node.create_publisher(Bool, "motion_enabled", 10)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        def spin_until(predicate, timeout):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
                if predicate():
                    return True
            return predicate()

        try:
            # 控制器 10ms 一次；诊断 1Hz。等到至少两条诊断，证明 timer 在跑。
            self.assertTrue(
                spin_until(
                    lambda: bool(cmd_received) and len(diag_received) >= 2, 4.0
                ),
                "disabled controller published no /cmd_vel or fewer than 2 diagnostics",
            )
            self.assertTrue(
                any(
                    abs(msg.linear.x) < 1e-9
                    and abs(msg.linear.y) < 1e-9
                    and abs(msg.linear.z) < 1e-9
                    and abs(msg.angular.x) < 1e-9
                    and abs(msg.angular.y) < 1e-9
                    and abs(msg.angular.z) < 1e-9
                    for msg in cmd_received
                ),
                "disabled controller did not publish an all-zero stop command",
            )

            first = json.loads(diag_received[-2].data)
            latest = json.loads(diag_received[-1].data)
            self.assertEqual(first["schema_version"], 1)
            self.assertEqual(latest["schema_version"], 1)
            self.assertEqual(latest["state"], "motion_disabled")
            self.assertFalse(latest["receive_traj"])
            self.assertFalse(latest["have_odom"])
            self.assertFalse(latest["motion_enabled"])
            self.assertTrue(latest["execution_frozen"])
            self.assertAlmostEqual(latest["cmd_vx"], 0.0)
            self.assertAlmostEqual(latest["cmd_vy"], 0.0)
            self.assertAlmostEqual(latest["cmd_wz"], 0.0)

            # 1Hz 频率的粗略校验：允许 CI 抖动，但不应是 10Hz 或只发一次。
            delta = latest["stamp"] - first["stamp"]
            self.assertGreaterEqual(delta, 0.4, "diagnostics published too fast")
            self.assertLessEqual(delta, 2.0, "diagnostics published too slowly")

            # 门控切换：无轨迹 + motion_enabled=true → no_traj，诊断仍持续。
            motion_pub.publish(Bool(data=True))
            self.assertTrue(
                spin_until(
                    lambda: any(
                        json.loads(msg.data).get("state") == "no_traj"
                        for msg in diag_received
                    ),
                    4.0,
                ),
                "diagnostics did not switch to no_traj after motion_enabled=true",
            )
            no_traj = json.loads(diag_received[-1].data)
            self.assertEqual(no_traj["state"], "no_traj")
            self.assertTrue(no_traj["motion_enabled"])
            self.assertFalse(no_traj["receive_traj"])
            self.assertFalse(no_traj["execution_frozen"])
            self.assertAlmostEqual(no_traj["cmd_vx"], 0.0)
            self.assertAlmostEqual(no_traj["cmd_vy"], 0.0)
            self.assertAlmostEqual(no_traj["cmd_wz"], 0.0)
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
