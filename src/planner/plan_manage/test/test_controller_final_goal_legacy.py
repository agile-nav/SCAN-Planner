"""legacy_3099824 到点判据：机器人到当前最终目标 < finish_dist 即停车确认。

只启动 closed_loop_controller，测试端扮演 FSM + 底盘。验证：
  1. legacy 不再有 final_approach、world 目标锁存和轨迹末尾兜底；
  2. 同一 goal_id 的目标位姿更新直接生效，机器人按最新目标判断到点；
  3. 机器人进入当前目标 finish_dist（0.1m）后，无需等待速度低于阈值、
     无需等待保持时间、无需最终段轨迹执行完成，立即发布 GoalArrival 并将指令置零；
  4. GoalArrival 的 goal_id / traj_id 与当前轨迹一致。

运行：
  colcon test --packages-select scan_planner --ctest-args -R controller_final_goal_legacy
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scan_planner_msgs.msg import Bspline, FinalGoal, GoalArrival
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
                "final_arrival_policy": "legacy_3099824",
                "final_approach_radius": 1.0,
                "finish_dist": 0.1,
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
                    actions=[launch.actions.Shutdown(reason="legacy final goal test complete")],
                ),
            ]
        ),
        {"controller": controller},
    )


class TestControllerFinalGoalLegacy(unittest.TestCase):
    GOAL_X = 0.5

    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    @staticmethod
    def make_odom(x):
        msg = Odometry()
        msg.header.frame_id = "world"
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = 0.0
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.w = 1.0
        # 故意保持非零速度：新判据不得再使用瞬时速度阈值。
        msg.twist.twist.linear.x = 0.3
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.linear.z = 0.0
        return msg

    @classmethod
    def make_bspline(cls, node, traj_id=1, goal_id=7):
        # 20 个控制点的长轨迹，final_segment=false：证明 legacy 判据既不依赖
        # final_segment，也不要求最终轨迹已执行完成。
        count = 20
        interval = 0.5
        points = []
        for i in range(count):
            alpha = float(i) / float(count - 1)
            points.append(Point(x=alpha * cls.GOAL_X, y=0.0, z=0.0))
        knots = [-3.0 * interval + interval * i for i in range(count + 3 + 1)]
        msg = Bspline()
        msg.order = 3
        msg.traj_id = traj_id
        msg.goal_id = goal_id
        msg.final_segment = False
        msg.start_time = node.get_clock().now().to_msg()
        msg.pos_pts = points
        msg.knots = knots
        return msg

    def test_legacy_distance_arrival_without_speed_or_completion(self, proc_info, controller):
        proc_info.assertWaitForStartup(process=controller, timeout=10)
        node = rclpy.create_node("controller_final_goal_legacy_test", context=self.context)
        goal_arrivals = []
        cmd_received = []
        diagnostics = []
        node.create_subscription(GoalArrival, "planning/goal_arrived", goal_arrivals.append, 10)
        node.create_subscription(Twist, "cmd_vel", cmd_received.append, 20)
        diag_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            String, "/closed_loop_controller/diagnostics", diagnostics.append, diag_qos
        )
        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        bspline_pub = node.create_publisher(Bspline, "planning/bspline", 10)
        goal_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        goal_pub = node.create_publisher(FinalGoal, "planning/final_goal", goal_qos)
        odom_x = [0.0]

        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)
        odom_timer = node.create_timer(
            0.02, lambda: odom_pub.publish(self.make_odom(odom_x[0]))
        )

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
            spin_for(0.3)
            goal = FinalGoal()
            goal.goal_id = 7
            goal.valid = True
            goal.goal = Point(x=self.GOAL_X, y=0.0, z=0.0)
            goal.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal)
            spin_for(0.1)
            bspline_pub.publish(self.make_bspline(node))

            # legacy 不再锁存目标位姿，也不再以 final_approach 作为到点前提。
            self.assertTrue(
                spin_until(
                    lambda: any(
                        (d := json.loads(msg.data)).get("final_arrival_policy") == "legacy_3099824"
                        and d.get("final_approach") is False
                        and d.get("final_target_locked") is False
                        for msg in diagnostics
                    ),
                    3.0,
                ),
                "legacy controller still exposes final_approach/target lock",
            )
            self.assertEqual(len(goal_arrivals), 0)

            # 同一 goal_id 的目标位姿更新应直接生效；机器人此时仍距新目标较远。
            goal_moved = FinalGoal()
            goal_moved.goal_id = 7
            goal_moved.valid = True
            goal_moved.goal = Point(x=0.8, y=0.0, z=0.0)
            goal_moved.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal_moved)
            spin_for(0.4)
            self.assertEqual(
                len(goal_arrivals),
                0,
                "legacy controller confirmed before reaching the updated final goal",
            )

            # 机器人距最新目标 0.05m；尽管轨迹末端是旧的 GOAL_X、final_segment=false、
            # 轨迹远未完成，且 odom 速度持续为 0.3 m/s，legacy 判据也必须立即确认。
            odom_x[0] = 0.75
            self.assertTrue(
                spin_until(lambda: len(goal_arrivals) > 0, 3.0),
                "legacy controller did not confirm at distance < finish_dist",
            )
            arrival = goal_arrivals[-1]
            self.assertEqual(arrival.goal_id, 7)
            self.assertEqual(arrival.traj_id, 1)

            self.assertTrue(
                spin_until(
                    lambda: any(
                        (d := json.loads(msg.data)).get("final_arrived") is True
                        and d.get("final_arrival_policy") == "legacy_3099824"
                        and d.get("final_target_locked") is False
                        for msg in diagnostics
                    ),
                    2.5,
                ),
                "diagnostics did not report legacy final arrival",
            )
            self.assertTrue(cmd_received)
            self.assertTrue(
                spin_until(
                    lambda: abs(cmd_received[-1].linear.x) < 1e-6
                    and abs(cmd_received[-1].linear.y) < 1e-6
                    and abs(cmd_received[-1].angular.z) < 1e-6,
                    1.0,
                ),
                "velocity command was not zeroed on legacy arrival",
            )
        finally:
            odom_timer.cancel()
            node.destroy_timer(odom_timer)
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
