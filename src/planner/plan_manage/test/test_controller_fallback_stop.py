"""没有后继局部轨迹时，控制器必须在到达旧轨迹末端前动态锁存急停。

用例：
  1. 非最终目标段、没有新轨迹：剩余弧长不足安全停车距离 → fallback_stop 锁存零速；
  2. 锁存期间到达的“起点远离当前位姿”的轨迹必须被忽略，不能直接恢复执行；
  3. 起点匹配的新轨迹解除锁存并恢复跟踪；
  4. 旧 goal_id 的轨迹即使末端就在最终目标上，也必须触发兜底；
  5. 目标版本匹配、末端就在最终目标容差内的最终段不触发兜底，正常进入最终到达流程。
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
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scan_planner_msgs.msg import Bspline, FinalGoal
from std_msgs.msg import String


@pytest.mark.launch_test
def generate_test_description():
    controller = launch_ros.actions.Node(
        package="scan_planner",
        executable="closed_loop_controller",
        name="closed_loop_controller",
        parameters=[
            {
                "motion_enabled_default": True,
                "heading_error_threshold": 0.8,
                "final_settle_time": 0.3,
            }
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription(
            [
                controller,
                launch_testing.actions.ReadyToTest(),
                launch.actions.TimerAction(
                    period=30.0,
                    actions=[launch.actions.Shutdown(reason="fallback stop test complete")],
                ),
            ]
        ),
        {"controller": controller},
    )


class TestControllerFallbackStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    @staticmethod
    def make_odom():
        msg = Odometry()
        msg.pose.pose.position.x = 0.0
        msg.pose.pose.position.y = 0.0
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.w = 1.0
        return msg

    @staticmethod
    def make_bspline(node, traj_id, step, goal_id=0, start_x=0.0):
        # 20 个控制点、均匀节点；knot 间隔 0.2s，缩短轨迹速度。
        count = 20
        interval = 0.2
        points = [Point(x=start_x + step * i, y=0.0, z=0.0) for i in range(count)]
        knots = [-3.0 * interval + interval * i for i in range(count + 3 + 1)]
        msg = Bspline()
        msg.order = 3
        msg.traj_id = traj_id
        msg.goal_id = goal_id
        msg.start_time = node.get_clock().now().to_msg()
        msg.pos_pts = points
        msg.knots = knots
        return msg

    def test_fallback_stop_latch_and_final_segment_exemption(
        self, proc_info, controller
    ):
        proc_info.assertWaitForStartup(process=controller, timeout=10)
        node = rclpy.create_node("controller_fallback_stop_test", context=self.context)
        cmd_received = []
        diag_received = []
        node.create_subscription(Twist, "cmd_vel", cmd_received.append, 20)
        diag_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            String, "/closed_loop_controller/diagnostics", diag_received.append, diag_qos
        )
        odom_pub = node.create_publisher(Odometry, "body_pose", 10)
        bspline_pub = node.create_publisher(Bspline, "planning/bspline", 10)
        goal_pub = node.create_publisher(FinalGoal, "planning/final_goal", diag_qos)

        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        def spin_for(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.02)

        def spin_until(predicate, timeout):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.02)
                if predicate():
                    return True
            return predicate()

        def latest_diag():
            if not diag_received:
                return None
            return json.loads(diag_received[-1].data)

        try:
            spin_for(0.2)
            for _ in range(20):
                odom_pub.publish(self.make_odom())
                spin_for(0.02)

            # 1) 非最终段 + 剩余弧长 0.051m < 安全余量0.1m，且不会再有新轨迹。
            bspline_pub.publish(self.make_bspline(node, 1, step=0.003))
            self.assertTrue(
                spin_until(
                    lambda: (d := latest_diag()) is not None
                    and d.get("state") == "fallback_stop"
                    and d.get("fallback_stop_latched") is True,
                    5.0,
                ),
                "controller did not latch fallback_stop for a non-final trajectory",
            )

            # 2) 急停锁存期间，起点离当前位姿10m的轨迹必须被拒绝，不得解除锁存。
            bspline_pub.publish(self.make_bspline(node, 2, step=0.25, start_x=10.0))
            spin_for(2.2)
            after_stale = latest_diag()
            self.assertEqual(after_stale.get("state"), "fallback_stop")
            self.assertTrue(after_stale.get("fallback_stop_latched"))

            # 3) 从当前位姿起、剩余弧长足够的新轨迹应解除锁存并恢复跟踪。
            bspline_pub.publish(self.make_bspline(node, 3, step=0.25))
            self.assertTrue(
                spin_until(
                    lambda: (d := latest_diag()) is not None
                    and d.get("fallback_stop_latched") is False
                    and d.get("state") == "track",
                    5.0,
                ),
                "controller did not resume after a valid start-matched trajectory",
            )

            # 4) 当前目标版本不匹配：轨迹末端即使就在目标上，也不能当成最终段。
            goal = FinalGoal()
            goal.goal_id = 7
            goal.valid = True
            goal.goal = Point(x=0.0, y=0.0, z=0.0)
            goal.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal)
            spin_for(0.3)
            bspline_pub.publish(self.make_bspline(node, 4, step=0.0, goal_id=6))
            self.assertTrue(
                spin_until(
                    lambda: (d := latest_diag()) is not None
                    and d.get("state") == "fallback_stop"
                    and d.get("fallback_stop_latched") is True,
                    5.0,
                ),
                "trajectory from an old goal version was not rejected by fallback",
            )

            # 5) 目标版本匹配且末端在最终目标容差内：解除锁存并正常最终到达。
            bspline_pub.publish(self.make_bspline(node, 5, step=0.0, goal_id=7))
            self.assertTrue(
                spin_until(
                    lambda: (d := latest_diag()) is not None
                    and d.get("final_arrived") is True
                    and d.get("state") == "final_arrived"
                    and d.get("fallback_stop_latched") is False,
                    5.0,
                ),
                "final segment was incorrectly treated as a no-successor fallback",
            )
            self.assertTrue(cmd_received)
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
