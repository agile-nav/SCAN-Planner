"""最终目标上下文 → 控制器主动停车 → GoalArrival 确认。

只启动 closed_loop_controller，不启动规划器。测试端扮演 FSM + 底盘：
  1. 先给一条沿 +y 的轨迹，且 odom 朝向与轨迹方向差 > heading 阈值：
     没有最终目标时控制器应停在 heading_freeze；
  2. 发布最终目标 FinalGoal（目标就在机器人当前位置附近）：
     控制器必须绕过航向硬阻塞，主动归零并等停稳，然后发布 GoalArrival；
  3. 确认 GoalArrival 的 goal_id / traj_id 与输入一致；
  4. 进入最终接近后，同 goal_id 的目标坐标更新不得改写本次到达判定的目标。

运行：
  colcon test --packages-select scan_planner --ctest-args -R controller_final_goal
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
from scan_planner_msgs.msg import Bspline, FinalGoal, GoalArrival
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
                "final_settle_time": 0.25,
                "final_speed_tolerance": 0.1,
                "final_approach_radius": 1.0,
                "finish_dist": 0.15,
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
                    actions=[launch.actions.Shutdown(reason="final-goal test complete")],
                ),
            ]
        ),
        {"controller": controller},
    )


class TestControllerFinalGoal(unittest.TestCase):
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
        msg.twist.twist.linear.x = 0.0
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.linear.z = 0.0
        return msg

    @staticmethod
    def make_bspline(node):
        # 沿 +y 的运动：odom yaw=0 时 yaw_error≈pi/2，会触发普通航向冻结。
        points = [Point(x=0.0, y=0.25 * i, z=0.0) for i in range(20)]
        knots = [-0.3 + 0.1 * i for i in range(20 + 3 + 1)]
        msg = Bspline()
        msg.order = 3
        msg.traj_id = 1
        msg.start_time = node.get_clock().now().to_msg()
        msg.pos_pts = points
        msg.knots = knots
        return msg

    def test_final_goal_bypasses_heading_guard_and_acknowledges(self, proc_info, controller):
        proc_info.assertWaitForStartup(process=controller, timeout=10)
        node = rclpy.create_node("controller_final_goal_test", context=self.context)
        cmd_received = []
        frozen_received = []
        goal_arrivals = []
        diagnostics = []
        node.create_subscription(Twist, "cmd_vel", cmd_received.append, 20)
        node.create_subscription(Bool, "planning/execution_frozen", frozen_received.append, 10)
        node.create_subscription(GoalArrival, "planning/goal_arrived", goal_arrivals.append, 10)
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

        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)
        # 持续发布“已停在目标处”的里程计：控制器用 odom 速度判断停稳。
        odom_timer = node.create_timer(0.02, lambda: odom_pub.publish(self.make_odom(0.0)))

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
            # 先让控制器收到里程计和一条朝向误差很大的轨迹。
            spin_for(0.3)
            bspline_pub.publish(self.make_bspline(node))
            self.assertTrue(
                spin_until(
                    lambda: any(msg.data for msg in frozen_received),
                    4.0,
                ),
                "setup failed: controller did not enter heading freeze without a final goal",
            )

            # 尚无最终目标：不得产生 GoalArrival。
            spin_for(0.5)
            self.assertFalse(goal_arrivals, "must not confirm arrival without a valid FinalGoal")

            # 此时机器人在最终目标处，odom 速度 0；FinalGoal 应解除航向阻塞并走主动停稳。
            goal = FinalGoal()
            goal.goal_id = 7
            goal.valid = True
            goal.goal = Point(x=0.0, y=0.0, z=0.0)
            goal.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal)

            self.assertTrue(
                spin_until(lambda: len(goal_arrivals) > 0, 5.0),
                "controller did not publish GoalArrival after final goal became valid",
            )
            arrival = goal_arrivals[-1]
            self.assertEqual(arrival.goal_id, 7)
            self.assertEqual(arrival.traj_id, 1)

            # 最终状态必须已退出航向冻结；诊断应报告 final_arrived。
            self.assertTrue(
                spin_until(
                    lambda: any(
                        json.loads(msg.data).get("final_arrived") is True
                        and json.loads(msg.data).get("goal_valid") is True
                        and json.loads(msg.data).get("execution_frozen") is False
                        for msg in diagnostics
                    ),
                    2.5,
                ),
                "diagnostics did not report latched final arrival",
            )
            self.assertTrue(cmd_received)
            self.assertEqual(frozen_received[-1].data, False)

            # 到达判定期间，同一 goal_id 的目标坐标更新只是 TF/定位漂移：
            #   不得改写本轮锁定的目标。随后收到同一目标的下一段轨迹时，
            #   控制器仍应按原目标再次进行最终停稳确认。
            goal_moved = FinalGoal()
            goal_moved.goal_id = 7
            goal_moved.valid = True
            goal_moved.goal = Point(x=2.0, y=0.0, z=0.0)
            goal_moved.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal_moved)
            spin_for(0.2)

            arrivals_before = len(goal_arrivals)
            traj2 = self.make_bspline(node)
            traj2.traj_id = 2
            bspline_pub.publish(traj2)
            self.assertTrue(
                spin_until(
                    lambda: len(goal_arrivals) > arrivals_before
                    and goal_arrivals[-1].traj_id == 2,
                    4.0,
                ),
                "same-goal_id pose drift overwrote the locked final target",
            )
            self.assertEqual(goal_arrivals[-1].goal_id, 7)
        finally:
            odom_timer.cancel()
            node.destroy_timer(odom_timer)
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
