"""降级外部路径接口的 launch 测试。

启动测试专用 mock_global_planner.py，向 /goal_3d 发一个目标，
确认它按 success 模式在 /global_path 返回以该目标为终点的路径。
"""

import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import SingleThreadedExecutor


@pytest.mark.launch_test
def generate_test_description():
    mock = launch_ros.actions.Node(
        package="scan_planner",
        executable="mock_global_planner.py",
        name="mock_global_planner",
        output="screen",
        additional_env={"MOCK_MODE": "success", "MOCK_DELAY": "0.1"},
    )
    return (
        launch.LaunchDescription(
            [
                mock,
                launch_testing.actions.ReadyToTest(),
                launch.actions.TimerAction(
                    period=8.0,
                    actions=[launch.actions.Shutdown(reason="mock path test complete")],
                ),
            ]
        ),
        {"mock": mock},
    )


class TestDegradeExternalMock(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_mock_returns_path_to_goal(self, proc_info, mock):
        proc_info.assertWaitForStartup(process=mock, timeout=10)
        node = rclpy.create_node("degrade_mock_test", context=self.context)
        paths = []
        node.create_subscription(Path, "/global_path", paths.append, 10)
        pub = node.create_publisher(PoseStamped, "/goal_3d", 10)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)
        goal = PoseStamped()
        goal.header.frame_id = "world"
        goal.pose.position.x = -5.5
        goal.pose.position.y = 1.45
        goal.pose.position.z = 0.4
        goal.pose.orientation.w = 1.0
        try:
            deadline = time.monotonic() + 5.0
            next_pub = 0.0
            while time.monotonic() < deadline and not paths:
                now = time.monotonic()
                if now >= next_pub:
                    pub.publish(goal)
                    next_pub = now + 0.5
                executor.spin_once(timeout_sec=0.05)
        finally:
            pass
        self.assertTrue(paths, "mock_global_planner published no /global_path")
        self.assertEqual(len(paths[0].poses), 11)
        last = paths[0].poses[-1].pose.position
        self.assertAlmostEqual(last.x, -5.5, places=2)
        self.assertAlmostEqual(last.y, 1.45, places=2)
        node.destroy_node()
