"""有轨迹时角度大 → 控制器必须先原地转（不前进）。

【测什么】
  只启动 closed_loop_controller，不启动规划器。
  测试端扮演“规划器 + 底盘”：
    1. 发布 body_pose（yaw=0）和一条沿 +y 方向的 B 样条；
    2. 控制器应进入 heading_freeze：
       /cmd_vel.linear≈0、/cmd_vel.angular.z>0、/planning/execution_frozen=true；
    3. 诊断话题应出现 state=heading_freeze，且 yaw_error>阈值；
    4. 把 body_pose 的 yaw 转到 +90°，控制器应释放冻结：
       execution_frozen=false，诊断 state 回到 track/finish_stop。

  这不是“无轨迹也原地转”的测试；无轨迹时控制器保持不动是正确行为。

【怎么跑】
  colcon test --packages-select scan_planner --ctest-args -R controller_heading
"""

import json
import math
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scan_planner_msgs.msg import Bspline
from std_msgs.msg import Bool, String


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
                    period=20.0,
                    actions=[launch.actions.Shutdown(reason="heading freeze test complete")],
                ),
            ]
        ),
        {"controller": controller},
    )


class TestControllerHeadingFreeze(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    @staticmethod
    def make_odom(yaw):
        msg = Odometry()
        msg.pose.pose.position.x = 0.0
        msg.pose.pose.position.y = 0.0
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return msg

    @staticmethod
    def make_bspline(node):
        # order=3, 20 个控制点，沿 +y 直线；均匀 knots 与控制器解析要求一致。
        points = [Point(x=0.0, y=0.25 * i, z=0.0) for i in range(20)]
        knots = [-0.3 + 0.1 * i for i in range(20 + 3 + 1)]
        msg = Bspline()
        msg.order = 3
        msg.traj_id = 1
        msg.start_time = node.get_clock().now().to_msg()
        msg.pos_pts = points
        msg.knots = knots
        return msg

    def test_heading_freeze_and_release(self, proc_info, controller):
        proc_info.assertWaitForStartup(process=controller, timeout=10)
        node = rclpy.create_node("controller_heading_freeze_test", context=self.context)
        cmd_received = []
        frozen_received = []
        diag_received = []
        node.create_subscription(Twist, "cmd_vel", cmd_received.append, 20)
        node.create_subscription(
            Bool, "planning/execution_frozen", frozen_received.append, 10
        )
        diag_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            String, "/closed_loop_controller/diagnostics", diag_received.append, diag_qos
        )
        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        bspline_pub = node.create_publisher(Bspline, "planning/bspline", 10)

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

        try:
            # 先让控制器收到里程计（yaw=0），再发沿 +y 的轨迹。
            for _ in range(20):
                odom_pub.publish(self.make_odom(0.0))
                spin_for(0.02)
            bspline_pub.publish(self.make_bspline(node))

            # 1) 必须进入冻结 + 原地转向
            self.assertTrue(
                spin_until(
                    lambda: any(msg.data for msg in frozen_received)
                    and any(abs(msg.angular.z) > 0.1 for msg in cmd_received),
                    4.0,
                ),
                "controller did not enter heading freeze / publish angular velocity",
            )
            heading_cmds = [m for m in cmd_received if abs(m.angular.z) > 0.1]
            self.assertTrue(heading_cmds, "no rotation command")
            self.assertTrue(
                all(abs(m.linear.x) < 0.05 and abs(m.linear.y) < 0.05 for m in heading_cmds),
                "heading freeze must not drive forward",
            )

            # 2) 诊断话题应体现 heading_freeze 和 yaw_error
            self.assertTrue(
                spin_until(
                    lambda: any(
                        json.loads(msg.data).get("state") == "heading_freeze"
                        for msg in diag_received
                    ),
                    3.0,
                ),
                "diagnostics did not report heading_freeze",
            )
            heading_diag = next(
                json.loads(msg.data)
                for msg in diag_received
                if json.loads(msg.data).get("state") == "heading_freeze"
            )
            self.assertGreater(
                abs(heading_diag["yaw_error"]),
                heading_diag["heading_error_threshold"],
                "heading_freeze state should have yaw_error above threshold",
            )
            self.assertAlmostEqual(heading_diag["cmd_vx"], 0.0)
            self.assertAlmostEqual(heading_diag["cmd_vy"], 0.0)
            self.assertGreater(abs(heading_diag["cmd_wz"]), 0.1)

            # 3) 把里程计转到 +90°，控制器应释放冻结并恢复跟踪
            true_seen_at = len(frozen_received)
            for _ in range(20):
                odom_pub.publish(self.make_odom(math.pi / 2.0))
                spin_for(0.02)
            self.assertTrue(
                spin_until(
                    lambda: any(
                        not msg.data
                        for msg in frozen_received[true_seen_at:]
                    ),
                    4.0,
                ),
                "controller did not release heading freeze after yaw aligned",
            )
            self.assertTrue(
                spin_until(
                    lambda: any(
                        json.loads(msg.data).get("state") in ("track", "finish_stop")
                        for msg in diag_received
                    ),
                    3.0,
                ),
                "diagnostics did not return to track/finish_stop",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
