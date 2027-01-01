"""cancel 清除控制器轨迹的启动测试。

只启动 closed_loop_controller，测试端扮演规划器与底盘：
  1. 发布普通轨迹，控制器应进入接收轨迹状态；
  2. 发布不带清除标记的静止停车轨迹，控制器仍保持轨迹（pause 等场景）；
  3. 发布带 clear_trajectory=true 的停车轨迹，控制器应清除当前轨迹、
     进入 no_traj，并持续发布零速指令；
  4. 之后再发布普通轨迹，控制器应重新接收并恢复跟踪。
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
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from scan_planner_msgs.msg import Bspline
from std_msgs.msg import String


@pytest.mark.launch_test
def generate_test_description():
    controller = launch_ros.actions.Node(
        package="scan_planner",
        executable="closed_loop_controller",
        name="closed_loop_controller",
        parameters=[
            {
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
                    actions=[
                        launch.actions.Shutdown(
                            reason="trajectory clear test complete"
                        )
                    ],
                ),
            ]
        ),
        {"controller": controller},
    )


class TestControllerTrajectoryClear(unittest.TestCase):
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
        msg.pose.pose.position.z = 0.5
        msg.pose.pose.orientation.w = 1.0
        return msg

    @staticmethod
    def make_bspline(node, points, traj_id, clear_trajectory=False):
        order = 3
        msg = Bspline()
        msg.order = order
        msg.traj_id = traj_id
        msg.start_time = node.get_clock().now().to_msg()
        msg.pos_pts = points
        msg.knots = [
            -0.3 + 0.1 * i for i in range(len(points) + order + 1)
        ]
        msg.final_segment = False
        msg.clear_trajectory = clear_trajectory
        return msg

    def test_clear_marker_resets_controller_trajectory(self, proc_info, controller):
        proc_info.assertWaitForStartup(process=controller, timeout=10)
        node = rclpy.create_node("controller_trajectory_clear_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        bspline_pub = node.create_publisher(Bspline, "planning/bspline", 10)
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

        def pump(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                odom_pub.publish(self.make_odom())
                executor.spin_once(timeout_sec=0.02)

        def pump_until(predicate, timeout):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                odom_pub.publish(self.make_odom())
                executor.spin_once(timeout_sec=0.02)
                if predicate():
                    return True
            return predicate()

        def latest_diag():
            if not diag_received:
                return {}
            try:
                return json.loads(diag_received[-1].data)
            except Exception:
                return {}

        moving = [Point(x=0.0, y=0.25 * i, z=0.5) for i in range(20)]
        stop = [Point(x=0.0, y=0.0, z=0.5) for _ in range(6)]

        try:
            pump(0.3)
            bspline_pub.publish(self.make_bspline(node, moving, traj_id=1))
            self.assertTrue(
                pump_until(
                    lambda: latest_diag().get("traj_id") == 1
                    and latest_diag().get("receive_traj") is True,
                    4.0,
                ),
                f"controller did not receive normal trajectory; last={latest_diag()}",
            )

            # 普通停车轨迹（pause/急停路径）不得清除当前轨迹。
            bspline_pub.publish(
                self.make_bspline(
                    node, stop, traj_id=2, clear_trajectory=False
                )
            )
            self.assertTrue(
                pump_until(
                    lambda: latest_diag().get("traj_id") == 2
                    and latest_diag().get("receive_traj") is True,
                    4.0,
                ),
                f"non-clear stop trajectory should remain tracked; last={latest_diag()}",
            )
            pump(0.15)
            self.assertTrue(
                latest_diag().get("receive_traj"),
                "non-clear stop trajectory unexpectedly cleared",
            )

            # cancel 标记：清除当前轨迹，进入 no_traj，不执行该停车轨迹。
            bspline_pub.publish(
                self.make_bspline(
                    node, stop, traj_id=3, clear_trajectory=True
                )
            )
            self.assertTrue(
                pump_until(
                    lambda: latest_diag().get("state") == "no_traj"
                    and latest_diag().get("receive_traj") is False,
                    4.0,
                ),
                f"clear marker did not enter no_traj; last={latest_diag()}",
            )
            cleared = latest_diag()
            self.assertEqual(cleared.get("traj_id"), 0)
            self.assertAlmostEqual(cleared.get("cmd_vx", 1.0), 0.0)
            self.assertAlmostEqual(cleared.get("cmd_vy", 1.0), 0.0)
            self.assertAlmostEqual(cleared.get("cmd_wz", 1.0), 0.0)

            cmd_mark = len(cmd_received)
            pump(0.25)
            self.assertTrue(cmd_received[cmd_mark:], "no zero commands after clear")
            self.assertTrue(
                all(
                    abs(m.linear.x) < 1e-9
                    and abs(m.linear.y) < 1e-9
                    and abs(m.linear.z) < 1e-9
                    and abs(m.angular.x) < 1e-9
                    and abs(m.angular.y) < 1e-9
                    and abs(m.angular.z) < 1e-9
                    for m in cmd_received[cmd_mark:]
                ),
                "controller did not publish zero velocity after clearing trajectory",
            )

            # 清除后应能重新接收新轨迹。
            bspline_pub.publish(self.make_bspline(node, moving, traj_id=4))
            self.assertTrue(
                pump_until(
                    lambda: latest_diag().get("traj_id") == 4
                    and latest_diag().get("receive_traj") is True,
                    4.0,
                ),
                f"controller did not accept trajectory after clear; last={latest_diag()}",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
