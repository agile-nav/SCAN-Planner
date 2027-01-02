"""运动使能关闭时任务控制、缓存目标和恢复行为的启动测试。

只启动 scan_planner_node（mode1），测试端扮演外部世界：
  1. 空闲时关闭 /motion_enabled，下发目标只缓存，不进入 running；
     缓存目标不算活动任务，idle 下的 pause/cancel 仍被忽略，缓存目标也不会被清除；
     重新使能后目标才开始执行。
  2. 运行中关闭 /motion_enabled：状态保持 running；
     pause 仍被接受并进入 pause；在仍禁能时 resume 可以清除 pause 并回到 running，
     但不会规划/运动，直到重新使能。
  3. 运行中关闭 /motion_enabled 后 cancel 仍被接受，并按 cancel → idle 结束，
     enabled 保持 false。

本测试不连接真机，只使用模拟话题。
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
                    period=40.0,
                    actions=[
                        launch.actions.Shutdown(
                            reason="planner motion command contract test complete"
                        )
                    ],
                ),
            ]
        ),
        {"planner": planner},
    )


class TestPlannerMotionCommandContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_disabled_motion_task_commands(self, proc_info, planner):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        node = rclpy.create_node("planner_motion_command_contract_test", context=self.context)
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

        def make_goal(x=5.0):
            goal = PoseStamped()
            goal.header.frame_id = "world"
            goal.header.stamp = node.get_clock().now().to_msg()
            goal.pose.position.x = x
            goal.pose.position.z = 1.0
            goal.pose.orientation.w = 1.0
            return goal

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

        def payloads(mark=0):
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
                for payload in payloads(mark)
                if payload.get("state")
            ]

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

        def has_moving_bspline(mark=0):
            return any(not is_stationary(b) for b in bsplines[mark:])

        try:
            self.assertTrue(
                pump_until(lambda: "idle" in states(), 4.0),
                f"planner never reported idle; states={states()}",
            )
            pump(0.4)

            # ---- 1. 空闲 + 禁能：目标只缓存，空闲 pause/cancel 不能清掉缓存 ----
            disable_mark = len(statuses)
            motion_pub.publish(Bool(data=False))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is False
                        and payload.get("state") == "idle"
                        for payload in payloads(disable_mark)
                    ),
                    4.0,
                ),
                f"motion disabled was not reflected while idle; statuses={payloads(disable_mark)}",
            )
            pump(0.3)

            cache_status_mark = len(statuses)
            cache_bspline_mark = len(bsplines)
            goal_pub.publish(make_goal(5.0))
            pump(0.8)
            self.assertNotIn(
                "running",
                states(cache_status_mark),
                f"target received while disabled must only be cached; states={states(cache_status_mark)}",
            )
            self.assertFalse(
                has_moving_bspline(cache_bspline_mark),
                "target received while disabled unexpectedly published a moving trajectory",
            )

            ignored_mark = len(statuses)
            control_pub.publish(String(data="pause"))
            pump(0.15)
            control_pub.publish(String(data="cancel"))
            pump(0.3)
            ignored_states = states(ignored_mark)
            self.assertNotIn("pause", ignored_states)
            self.assertNotIn("cancel", ignored_states)
            self.assertNotIn("running", ignored_states)
            self.assertFalse(
                has_moving_bspline(cache_bspline_mark),
                "idle pause/cancel while a cached target exists must not start motion",
            )

            # 重新使能：仍保留的缓存目标开始执行，证明上面的 cancel 没有清掉它。
            enable_mark = len(statuses)
            enable_bspline_mark = len(bsplines)
            motion_pub.publish(Bool(data=True))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is True
                        and payload.get("state") == "running"
                        for payload in payloads(enable_mark)
                    ),
                    8.0,
                ),
                f"cached target did not start after motion enabled; statuses={payloads(enable_mark)}",
            )
            self.assertTrue(
                pump_until(lambda: has_moving_bspline(enable_bspline_mark), 12.0),
                "motion enabled did not produce a moving trajectory for the cached target",
            )

            # ---- 2. 运行中禁能：pause 仍响应；禁能期间 resume 清 pause 但不规划 ----
            running_disable_mark = len(statuses)
            motion_pub.publish(Bool(data=False))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is False
                        and payload.get("state") == "running"
                        for payload in payloads(running_disable_mark)
                    ),
                    4.0,
                ),
                f"motion disabled changed running task state; statuses={payloads(running_disable_mark)}",
            )

            pause_mark = len(statuses)
            control_pub.publish(String(data="pause"))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is False
                        and payload.get("state") == "pause"
                        for payload in payloads(pause_mark)
                    ),
                    5.0,
                ),
                f"pause was not accepted while motion disabled; statuses={payloads(pause_mark)}",
            )

            resume_mark = len(statuses)
            resume_bspline_mark = len(bsplines)
            control_pub.publish(String(data="resume"))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is False
                        and payload.get("state") == "running"
                        for payload in payloads(resume_mark)
                    ),
                    5.0,
                ),
                f"resume while motion disabled did not clear pause; statuses={payloads(resume_mark)}",
            )
            pump(0.8)
            self.assertFalse(
                has_moving_bspline(resume_bspline_mark),
                "resume while motion disabled must not plan until motion is enabled",
            )

            replan_bspline_mark = len(bsplines)
            motion_pub.publish(Bool(data=True))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is True
                        and payload.get("state") == "running"
                        for payload in payloads(resume_mark)
                    ),
                    5.0,
                ),
                f"motion enabled was not reflected after disabled resume; statuses={payloads(resume_mark)}",
            )
            self.assertTrue(
                pump_until(lambda: has_moving_bspline(replan_bspline_mark), 12.0),
                "motion enable after disabled resume did not replan the task",
            )

            # ---- 3. 运行中禁能：cancel 仍被接受，并保持 enabled=false ----
            cancel_disable_mark = len(statuses)
            motion_pub.publish(Bool(data=False))
            self.assertTrue(
                pump_until(
                    lambda: any(
                        payload.get("enabled") is False
                        and payload.get("state") == "running"
                        for payload in payloads(cancel_disable_mark)
                    ),
                    4.0,
                ),
                f"motion disabled was not reflected before cancel; statuses={payloads(cancel_disable_mark)}",
            )

            cancel_mark = len(statuses)
            control_pub.publish(String(data="cancel"))
            self.assertTrue(
                pump_until(
                    lambda: "cancel" in states(cancel_mark)
                    and states(cancel_mark)[-1:] == ["idle"],
                    8.0,
                ),
                f"cancel while motion disabled did not end the task; states={states(cancel_mark)}",
            )
            cancel_sequence = states(cancel_mark)
            self.assertEqual(
                cancel_sequence.count("cancel"),
                1,
                f"cancel while disabled must be single-shot; states={cancel_sequence}",
            )
            cancel_pos = cancel_sequence.index("cancel")
            self.assertLess(
                cancel_pos + 1,
                len(cancel_sequence),
                f"cancel while disabled must be followed by idle; states={cancel_sequence}",
            )
            self.assertEqual(cancel_sequence[cancel_pos + 1], "idle")
            self.assertTrue(
                all(state == "idle" for state in cancel_sequence[cancel_pos + 1 :]),
                f"cancel while disabled must stay idle after the event; states={cancel_sequence}",
            )
            final_payload = payloads(cancel_mark)[-1]
            self.assertEqual(final_payload.get("state"), "idle")
            self.assertIs(final_payload.get("enabled"), False)
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
