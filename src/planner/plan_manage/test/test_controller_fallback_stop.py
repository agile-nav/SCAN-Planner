"""没有后继局部轨迹时，控制器必须在到达旧轨迹末端前动态锁存急停。

用例：
  1. 非最终目标段、没有新轨迹：剩余弧长不足安全停车距离 → fallback_stop 锁存零速，
     并发布带 recovery_id 的 ControllerFallback 请求；
  2. 锁存期间，不带本次 recovery_id 的轨迹必须被忽略，不能解除锁存；
  3. 带匹配 recovery_id 的新轨迹解除锁存并恢复跟踪；即使起点远离 odom、
     B-spline.goal_id 落后，也不得再用固定距离/目标代数硬拒收；
  4. 末端已落在当前最终目标容差内时，即使 B-spline 的 goal_id 落后于当前
     final_goal（目标上下文刷新滞后），也必须按最终段处理，不得提前急停；
  5. 已进入当前最终目标的 final_approach 时，即使当前 B-spline 没有空间前进量
     （异常/占位轨迹边界），兜底也不得抢占最终接近/到点逻辑。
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
from scan_planner_msgs.msg import Bspline, ControllerFallback, FinalGoal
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
                "final_arrival_policy": "current",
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
    def make_bspline(
        node, traj_id, step, goal_id=0, start_x=0.0, recovery_id=0, final_segment=False
    ):
        # 20 个控制点、均匀节点；knot 间隔 0.2s，缩短轨迹速度。
        count = 20
        interval = 0.2
        points = [Point(x=start_x + step * i, y=0.0, z=0.0) for i in range(count)]
        knots = [-3.0 * interval + interval * i for i in range(count + 3 + 1)]
        msg = Bspline()
        msg.order = 3
        msg.traj_id = traj_id
        msg.goal_id = goal_id
        msg.recovery_id = recovery_id
        msg.final_segment = final_segment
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
        fallback_received = []
        node.create_subscription(Twist, "cmd_vel", cmd_received.append, 20)
        diag_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            String, "/closed_loop_controller/diagnostics", diag_received.append, diag_qos
        )
        node.create_subscription(
            ControllerFallback,
            "planning/controller_fallback",
            fallback_received.append,
            diag_qos,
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

            # 先给一个远离机器人的最终目标，保证下面的恢复轨迹不会被
            # final_approach / 到点逻辑截获，同时可以验证 goal_id 已不再参与
            # 兜底恢复的硬验收。
            goal = FinalGoal()
            goal.goal_id = 6
            goal.valid = True
            goal.goal = Point(x=-5.0, y=0.0, z=0.0)
            goal.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal)
            spin_for(0.3)

            # 1) 非最终段 + 剩余弧长 0.051m < 安全余量0.1m，且不会再有新轨迹。
            bspline_pub.publish(self.make_bspline(node, 1, step=0.003))
            self.assertTrue(
                spin_until(
                    lambda: (d := latest_diag()) is not None
                    and d.get("state") == "fallback_stop"
                    and d.get("fallback_stop_latched") is True
                    and len(fallback_received) > 0,
                    5.0,
                ),
                "controller did not latch fallback_stop for a non-final trajectory",
            )
            fallback_req = fallback_received[-1]
            self.assertTrue(fallback_req.latched)
            self.assertGreater(fallback_req.recovery_id, 0)

            # 2) 急停锁存期间，不带本次 recovery_id 的轨迹（起点再接近也不行）必须被忽略。
            bspline_pub.publish(
                self.make_bspline(node, 2, step=0.25, start_x=0.0, recovery_id=0)
            )
            spin_for(2.2)
            after_stale = latest_diag()
            self.assertEqual(after_stale.get("state"), "fallback_stop")
            self.assertTrue(after_stale.get("fallback_stop_latched"))

            # 3) 带匹配 recovery_id 的新轨迹应解除锁存并恢复跟踪。故意让起点
            #    远离 odom、goal_id 落后于当前目标，确认不再用固定距离/目标代数
            #    做硬拒收。
            recovery_id = fallback_req.recovery_id
            bspline_pub.publish(
                self.make_bspline(
                    node, 3, step=0.25, goal_id=5, start_x=10.0, recovery_id=recovery_id
                )
            )
            self.assertTrue(
                spin_until(
                    lambda: (d := latest_diag()) is not None
                    and d.get("fallback_stop_latched") is False
                    and d.get("state") == "track"
                    and d.get("traj_id") == 3,
                    5.0,
                ),
                "controller did not resume after a recovery-id-matched trajectory",
            )
            self.assertTrue(
                spin_until(
                    lambda: any(
                        (not m.latched) and m.recovery_id == recovery_id
                        for m in fallback_received
                    ),
                    2.0,
                ),
                "controller did not publish fallback release for the accepted recovery",
            )

            # 4) final_segment=true 的轨迹即使 goal_id 落后（目标上下文刷新滞后），
            #    也属于最终段，不能被执行层兜底锁存抢占；但 goal_id 不匹配时
            #    不得确认到达。
            goal = FinalGoal()
            goal.goal_id = 7
            goal.valid = True
            goal.goal = Point(x=0.0, y=0.0, z=0.0)
            goal.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal)
            spin_for(0.3)
            bspline_pub.publish(
                self.make_bspline(node, 4, step=0.0, goal_id=6, final_segment=True)
            )
            self.assertTrue(
                spin_until(
                    lambda: (d := latest_diag()) is not None
                    and d.get("state") == "final_approach"
                    and d.get("traj_id") == 4
                    and d.get("fallback_stop_latched") is False
                    and d.get("final_arrived") is False,
                    5.0,
                ),
                "final segment with stale goal_id was incorrectly stopped by fallback",
            )

            # 5) final_approach 优先于兜底：B-spline 无空间前进量（末端仍在机器人
            #    当前位置），但机器人距当前最终目标仅0.5m；此时必须由最终接近逻辑
            #    接管，不能被兜底告警/锁存。
            #    规划器已改为发移动连接轨迹，这里保留控制器侧异常输入边界。
            goal = FinalGoal()
            goal.goal_id = 8
            goal.valid = True
            goal.goal = Point(x=0.5, y=0.0, z=0.0)
            goal.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal)
            spin_for(0.1)
            bspline_pub.publish(self.make_bspline(node, 5, step=0.0, goal_id=8))
            self.assertTrue(
                spin_until(
                    lambda: (d := latest_diag()) is not None
                    and d.get("state") == "final_approach"
                    and d.get("traj_id") == 5
                    and d.get("fallback_stop_latched") is False,
                    5.0,
                ),
                "fallback preempted final_approach with a non-goal trajectory end",
            )
            self.assertTrue(cmd_received)
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
