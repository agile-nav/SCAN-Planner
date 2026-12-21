"""没有控制器到达确认时，最终到达等待必须有界（fsm.final_arrival_timeout）。

只启动 scan_planner_node（mode1），测试端只喂里程计和目标，不启动控制器、
也不发送 GoalArrival。FSM 发布最终轨迹后应等待最终确认；超时后任务以 failed
收尾，而不是无限 running。这里把默认 15s 覆盖成 1s。

运行：
  colcon test --packages-select scan_planner --ctest-args -R planner_final_arrival_timeout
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
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scan_planner_msgs.msg import Bspline, FinalGoal
from std_msgs.msg import String


TASK_GOAL_QOS = QoSProfile(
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
        parameters=[
            config,
            {
                "fsm.navi_mode": 1,
                "fsm.motion_enabled_default": True,
                "fsm.final_arrival_timeout": 1.0,
            },
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription(
            [
                planner,
                launch_testing.actions.ReadyToTest(),
                launch.actions.TimerAction(
                    period=12.0,
                    actions=[launch.actions.Shutdown(reason="final arrival timeout test complete")],
                ),
            ]
        ),
        {"planner": planner},
    )


class TestPlannerFinalArrivalTimeout(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_final_wait_times_out_without_controller_ack(self, proc_info, planner):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        node = rclpy.create_node("planner_final_arrival_timeout_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        goal_pub = node.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        goal_contexts = []
        bsplines = []
        statuses = []
        node.create_subscription(FinalGoal, "planning/final_goal", goal_contexts.append, TASK_GOAL_QOS)
        node.create_subscription(Bspline, "planning/bspline", bsplines.append, 10)
        status_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(String, "/local_planner/status", statuses.append, status_qos)

        def pump(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                odom = Odometry()
                odom.header.frame_id = "world"
                odom.header.stamp = node.get_clock().now().to_msg()
                odom.pose.pose.position.z = 1.0
                odom.pose.pose.orientation.w = 1.0
                odom_pub.publish(odom)
                executor.spin_once(timeout_sec=0.02)

        def pump_until(predicate, timeout):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                pump(0.05)
                if predicate():
                    return True
            return predicate()

        def states():
            out = []
            for msg in statuses:
                try:
                    state = json.loads(msg.data).get("state")
                except Exception:
                    state = ""
                if state:
                    out.append(state)
            return out

        try:
            pump(0.4)
            goal = PoseStamped()
            goal.header.frame_id = "world"
            goal.header.stamp = node.get_clock().now().to_msg()
            goal.pose.position.x = 2.0
            goal.pose.position.z = 1.0
            goal.pose.orientation.w = 1.0
            goal_pub.publish(goal)

            self.assertTrue(
                pump_until(
                    lambda: any(g.valid for g in goal_contexts) and len(bsplines) > 0,
                    6.0,
                ),
                "planner did not publish final goal context and trajectory",
            )
            self.assertTrue(
                pump_until(lambda: "failed" in states(), 6.0),
                f"final arrival wait did not time out; states={states()}",
            )
            seq = states()
            self.assertNotIn("goal_reached", seq,
                             "timeout must never be reported as goal_reached")
            failed = [
                json.loads(msg.data) for msg in statuses
                if '"state":"failed"' in msg.data
            ]
            self.assertTrue(failed, "failed status payload missing")
            self.assertIn("stuck_giveup", failed[-1].get("msgs", []),
                          "final arrival timeout should fail with stuck_giveup")
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
