"""运动使能由 FSM 独占处理后的启动测试。

只启动 scan_planner_node（mode1），测试端扮演外部世界：
  1. 发布 odom 与目标，等待初始局部轨迹；
  2. 发 /motion_enabled=false：FSM 发布静止急停轨迹，任务状态仍为 running，
     /local_planner/status 只把 enabled 置 false，不得出现 pause；
  3. 失能期间不产生新的运动轨迹；
  4. 发 /motion_enabled=true：从当前 odom 重新规划出新的运动轨迹；
  5. 在 /mission/control=pause 期间切换 /motion_enabled=false/true，
     暂停状态不得被解除，也不会产生新的运动轨迹。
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
from std_msgs.msg import Bool, String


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
                # 关闭执行中的常规重规划，便于稳定观察运动使能切换。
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
                            reason="planner motion enable test complete"
                        )
                    ],
                ),
            ]
        ),
        {"planner": planner},
    )


class TestPlannerMotionEnable(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_motion_disable_stops_and_enable_replans(self, proc_info, planner):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        node = rclpy.create_node("planner_motion_enable_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        goal_pub = node.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        motion_pub = node.create_publisher(Bool, "/motion_enabled", 10)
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

        def status_payloads(mark=0):
            out = []
            for msg in statuses[mark:]:
                try:
                    out.append(json.loads(msg.data))
                except Exception:
                    pass
            return out

        def states(mark=0):
            return [
                payload.get("state", "")
                for payload in status_payloads(mark)
                if payload.get("state")
            ]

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

            # ---- false：静止轨迹 + enabled=false，任务状态保持 running ----
            status_mark = len(statuses)
            bspline_mark = len(bsplines)
            motion_pub.publish(Bool(data=False))
            self.assertTrue(
                pump_until(
                    lambda: any(is_stationary(b) for b in bsplines[bspline_mark:]),
                    5.0,
                ),
                "motion disabled did not publish a stationary emergency B-spline",
            )
            stop_idx = next(
                i
                for i in range(bspline_mark, len(bsplines))
                if is_stationary(bsplines[i])
            )
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is False
                        for payload in status_payloads(status_mark)
                    ),
                    4.0,
                ),
                f"motion disabled was not reflected in status.enabled; statuses={status_payloads(status_mark)}",
            )
            disabled_status = [
                p for p in status_payloads(status_mark) if p.get("enabled") is False
            ]
            self.assertEqual(
                disabled_status[-1].get("state"),
                "running",
                f"motion disabled must not change task state; status={disabled_status[-1]}",
            )
            self.assertNotIn(
                "pause",
                states(status_mark),
                "motion disabled must not be reported as pause",
            )
            self.assertNotIn("failed", states(status_mark))

            # 失能期间不得产生新的运动轨迹。
            pump(0.8)
            self.assertFalse(
                any(not is_stationary(b) for b in bsplines[stop_idx + 1 :]),
                "motion disabled unexpectedly published another moving trajectory",
            )

            # ---- true：重新从当前 odom 规划原任务 ----
            enable_status_mark = len(statuses)
            motion_pub.publish(Bool(data=True))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        not is_stationary(b) for b in bsplines[stop_idx + 1 :]
                    ),
                    12.0,
                ),
                "motion enabled did not replan a new local trajectory",
            )
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is True
                        for payload in status_payloads(enable_status_mark)
                    ),
                    4.0,
                ),
                f"motion enabled was not reflected in status.enabled; statuses={status_payloads(enable_status_mark)}",
            )

            # ---- pause 优先级：pause 期间切换 motion false/true 不能解除 pause ----
            pause_status_mark = len(statuses)
            pause_bspline_mark = len(bsplines)
            control_pub.publish(String(data="pause"))
            self.assertTrue(
                pump_until(lambda: "pause" in states(pause_status_mark), 5.0),
                f"pause state was not reported; states={states(pause_status_mark)}",
            )
            self.assertTrue(
                pump_until(
                    lambda: any(
                        is_stationary(b) for b in bsplines[pause_bspline_mark:]
                    ),
                    5.0,
                ),
                "pause did not publish a stationary emergency B-spline",
            )

            after_pause_mark = len(statuses)
            motion_pub.publish(Bool(data=False))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is False
                        and payload.get("state") == "pause"
                        for payload in status_payloads(after_pause_mark)
                    ),
                    4.0,
                ),
                "motion disabled was not reflected while paused",
            )

            after_disable_mark = len(statuses)
            motion_pub.publish(Bool(data=True))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is True
                        and payload.get("state") == "pause"
                        for payload in status_payloads(after_disable_mark)
                    ),
                    4.0,
                ),
                "motion enabled while paused was not reflected while staying paused",
            )
            self.assertNotIn(
                "running",
                states(after_disable_mark),
                "motion_enabled=true must not clear /mission/control=pause",
            )
            self.assertFalse(
                any(
                    not is_stationary(b)
                    for b in bsplines[pause_bspline_mark:]
                ),
                "motion_enabled=true while paused unexpectedly replanned",
            )

            # ---- 显式 resume 后才恢复任务 ----
            resume_status_mark = len(statuses)
            resume_bspline_mark = len(bsplines)
            control_pub.publish(String(data="resume"))
            self.assertTrue(
                pump_until(lambda: "running" in states(resume_status_mark), 5.0),
                f"resume did not restore running; states={states(resume_status_mark)}",
            )
            self.assertTrue(
                pump_until(
                    lambda: any(
                        not is_stationary(b)
                        for b in bsplines[resume_bspline_mark:]
                    ),
                    12.0,
                ),
                "resume did not replan after paused motion-enable toggles",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
