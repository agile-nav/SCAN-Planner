"""最终段轨迹完成 + 位置容差 + 零指令保持 → GoalArrival 确认。

只启动 closed_loop_controller，不启动规划器。测试端扮演 FSM + 底盘：
  1. 发布最终目标，并先给一条 final_segment=false 的普通轨迹，即使机器人停在
     最终目标上也绝不能发布 GoalArrival；
  2. 发布 final_segment=true 的最终段轨迹；
  3. 最终轨迹执行完成前不能确认到达（即使机器人已经在最终轨迹末端）；
  4. 执行期间同一 goal_id 的目标世界坐标更新不影响固定到达目标（最终轨迹末端）；
  5. 最终轨迹执行完成后，零指令保持 final_hold_time 才发布 GoalArrival，
     且 goal_id / traj_id 与当前轨迹一致。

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
                "final_hold_time": 0.25,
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
    START = Point(x=0.0, y=0.0, z=0.0)
    FINAL_POINT = Point(x=0.0, y=4.75, z=0.0)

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
        msg.pose.pose.position.y = 4.75
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.twist.twist.linear.x = 0.0
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.linear.z = 0.0
        return msg

    @classmethod
    def make_bspline(cls, node, traj_id, final_segment, goal_id=7):
        # 10 个控制点、均匀节点：前 3 个固定在起点、后 3 个固定在终点，
        # 曲线首尾严格等于起终点，时长 = (10-3) * 0.1 = 0.7 s。
        count = 10
        interval = 0.1
        points = []
        for i in range(count):
            if i < 3:
                alpha = 0.0
            elif i >= count - 3:
                alpha = 1.0
            else:
                alpha = (i - 2) / float(count - 5)
            points.append(
                Point(
                    x=cls.START.x + alpha * (cls.FINAL_POINT.x - cls.START.x),
                    y=cls.START.y + alpha * (cls.FINAL_POINT.y - cls.START.y),
                    z=cls.START.z + alpha * (cls.FINAL_POINT.z - cls.START.z),
                )
            )
        knots = [-3.0 * interval + interval * i for i in range(count + 3 + 1)]
        msg = Bspline()
        msg.order = 3
        msg.traj_id = traj_id
        msg.goal_id = goal_id
        msg.final_segment = final_segment
        msg.start_time = node.get_clock().now().to_msg()
        msg.pos_pts = points
        msg.knots = knots
        return msg

    def test_final_segment_completion_and_zero_command_hold(self, proc_info, controller):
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
            spin_for(0.3)
            goal = FinalGoal()
            goal.goal_id = 7
            goal.valid = True
            goal.goal = Point(x=0.0, y=4.75, z=0.0)
            goal.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal)

            # 1) 普通轨迹（final_segment=false）即使末端在最终目标处，也不能确认到达。
            bspline_pub.publish(self.make_bspline(node, 1, False))
            spin_for(0.9)
            self.assertEqual(
                len(goal_arrivals),
                0,
                "non-final trajectory must never trigger GoalArrival",
            )

            # 2) 最终段轨迹：必须在轨迹执行完成 + 零指令保持后确认。
            bspline_pub.publish(self.make_bspline(node, 2, True))
            spin_for(0.3)
            # 0.3s < 0.7s 轨迹时长：此时尚未执行完成，不得确认。
            self.assertEqual(
                len(goal_arrivals),
                0,
                "GoalArrival published before final trajectory completion",
            )

            # 3) 同一 goal_id 的目标世界坐标漂移：到达目标应固定为最终轨迹末端。
            goal_moved = FinalGoal()
            goal_moved.goal_id = 7
            goal_moved.valid = True
            goal_moved.goal = Point(x=2.0, y=0.0, z=0.0)
            goal_moved.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal_moved)

            self.assertTrue(
                spin_until(lambda: len(goal_arrivals) > 0, 4.0),
                "controller did not publish GoalArrival after final trajectory completion",
            )
            arrival = goal_arrivals[-1]
            self.assertEqual(arrival.goal_id, 7)
            self.assertEqual(arrival.traj_id, 2)

            # 4) 诊断确认最终段完成、零指令保持后已锁存到达。
            self.assertTrue(
                spin_until(
                    lambda: any(
                        (d := json.loads(msg.data)).get("final_arrived") is True
                        and d.get("final_segment") is True
                        and d.get("final_traj_complete") is True
                        and d.get("goal_valid") is True
                        for msg in diagnostics
                    ),
                    2.5,
                ),
                "diagnostics did not report final segment completion + arrival",
            )
            self.assertTrue(cmd_received)
            self.assertFalse(frozen_received[-1].data)
        finally:
            odom_timer.cancel()
            node.destroy_timer(odom_timer)
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
