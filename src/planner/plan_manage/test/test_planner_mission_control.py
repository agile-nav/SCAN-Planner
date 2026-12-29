"""任务控制 pause/resume 的启动测试。

只启动 scan_planner_node（mode1），测试端扮演外部世界：
  1. 发布 odom 与目标，等待初始局部轨迹；
  2. 发 pause，验证 /local_planner/status 变为 pause 且发布一条静止急停 B 样条；
  3. 暂停期间等待超过 emergency_stop_timeout，不得自动恢复或 failed；
  4. 发 resume，验证状态回到 running，并从当前 odom 重新规划出新的局部轨迹。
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
                "fsm.fail_safe": True,
                # 本测试专用：缩短急停超时，确保 pause 不会误走自动恢复/超时退出。
                "fsm.emergency_stop_timeout": 0.5,
                # 关闭执行中的常规重规划，便于稳定观察 pause/resume。
                "fsm.thresh_no_replan": 100.0,
                "fsm.thresh_replan": 100.0,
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
                    period=35.0,
                    actions=[
                        launch.actions.Shutdown(
                            reason="planner mission control test complete"
                        )
                    ],
                ),
            ]
        ),
        {"planner": planner},
    )


class TestPlannerMissionControl(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_pause_publishes_stop_trajectory_and_resume_replans(
        self, proc_info, planner
    ):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        node = rclpy.create_node("planner_mission_control_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        goal_pub = node.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        control_pub = node.create_publisher(
            String,
            "/mission/control",
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        bsplines = []
        statuses = []
        node.create_subscription(Bspline, "planning/bspline", bsplines.append, 10)
        status_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(String, "/local_planner/status", statuses.append, status_qos)

        def make_odom():
            odom = Odometry()
            odom.header.frame_id = "world"
            odom.header.stamp = node.get_clock().now().to_msg()
            odom.pose.pose.position.z = 1.0
            odom.pose.pose.orientation.w = 1.0
            return odom

        def pump(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                odom_pub.publish(make_odom())
                executor.spin_once(timeout_sec=0.02)

        def pump_until(predicate, timeout):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                odom_pub.publish(make_odom())
                executor.spin_once(timeout_sec=0.02)
                if predicate():
                    return True
            return predicate()

        def is_stationary(msg):
            if not msg.pos_pts:
                return False
            p0 = msg.pos_pts[0]
            return all(
                abs(p.x - p0.x) <= 1e-6
                and abs(p.y - p0.y) <= 1e-6
                and abs(p.z - p0.z) <= 1e-6
                for p in msg.pos_pts
            )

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
            pump(0.8)
            goal = PoseStamped()
            goal.header.frame_id = "world"
            goal.header.stamp = node.get_clock().now().to_msg()
            goal.pose.position.x = 5.0
            goal.pose.position.z = 1.0
            goal.pose.orientation.w = 1.0
            goal_pub.publish(goal)

            self.assertTrue(
                pump_until(lambda: len(bsplines) > 0, 12.0),
                "planner did not publish an initial local trajectory",
            )
            self.assertTrue(
                pump_until(lambda: "running" in states(), 5.0),
                f"planner did not report running; states={states()}",
            )

            pause_mark = len(bsplines)
            control_pub.publish(String(data="pause"))
            self.assertTrue(
                pump_until(lambda: "pause" in states(), 5.0),
                f"pause state was not reported; states={states()}",
            )
            self.assertTrue(
                pump_until(
                    lambda: any(is_stationary(b) for b in bsplines[pause_mark:]),
                    5.0,
                ),
                "pause did not publish a stationary emergency B-spline",
            )
            stop_idx = next(
                i
                for i in range(pause_mark, len(bsplines))
                if is_stationary(bsplines[i])
            )

            # 暂停期间超过急停超时后仍必须保持 pause，不能自动恢复或 failed。
            pump(1.2)
            self.assertEqual(
                states()[-1:],
                ["pause"],
                f"pause did not remain active after emergency timeout; states={states()}",
            )
            self.assertNotIn("failed", states(), "pause must not turn into failed")
            self.assertFalse(
                any(
                    not is_stationary(b)
                    for b in bsplines[stop_idx + 1 :]
                ),
                "pause unexpectedly published another moving trajectory",
            )

            control_pub.publish(String(data="resume"))
            self.assertTrue(
                pump_until(lambda: states()[-1:] == ["running"], 5.0),
                f"resume did not report running; states={states()}",
            )
            self.assertTrue(
                pump_until(
                    lambda: any(
                        not is_stationary(b) for b in bsplines[stop_idx + 1 :]
                    ),
                    12.0,
                ),
                "resume did not replan a new local trajectory",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
