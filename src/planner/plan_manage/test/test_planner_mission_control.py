"""任务控制 pause/resume 的启动测试。

只启动 scan_planner_node（mode1），测试端扮演外部世界：
  0. idle 下发送 cancel 必须被忽略（不产生 cancel 状态、不下发停车轨迹）；
  1. 发布 odom 与目标，等待初始局部轨迹；
  2. 发 pause，验证 /local_planner/status 变为 pause 且发布一条静止急停 B 样条；
  3. 暂停期间等待超过 emergency_stop_timeout，不得自动恢复或 failed；
  4. 发 resume，验证状态回到 running，并从当前 odom 重新规划出新的局部轨迹；
  5. 连续发两次 cancel，验证只上报一帧、紧随 idle（不出现 cancel→cancel）；
     不再产生运动轨迹，且之后可接收新的目标重新进入 running；
  6. 在 pause 状态下发送 cancel，验证 pause→cancel→idle 仍正常。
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

    def test_pause_resume_cancel_lifecycle(self, proc_info, planner):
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
            # idle 下没有活动任务：cancel 必须被忽略，不能产生 idle→cancel，
            #   也不能下发停车/清轨迹 B 样条（否则旧实现会在这里报 cancel）。
            idle_status_mark = len(statuses)
            idle_bspline_mark = len(bsplines)
            control_pub.publish(String(data="cancel"))
            pump(0.4)
            self.assertNotIn(
                "cancel",
                states()[idle_status_mark:],
                f"idle cancel must be ignored; states={states()[idle_status_mark:]}",
            )
            self.assertEqual(
                len(bsplines),
                idle_bspline_mark,
                "idle cancel must not publish a stop trajectory",
            )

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
            self.assertFalse(
                bsplines[stop_idx].clear_trajectory,
                "pause stop trajectory must not clear the controller trajectory",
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
            pump(0.2)

            state_mark = len(states())
            bspline_mark = len(bsplines)
            # 连续两次 cancel：第一次清任务，第二次必须被 no-active-task 守卫忽略。
            control_pub.publish(String(data="cancel"))
            control_pub.publish(String(data="cancel"))
            self.assertTrue(
                pump_until(
                    lambda: "cancel" in states()[state_mark:]
                    and states()[-1:] == ["idle"],
                    6.0,
                ),
                f"cancel did not report once then return to idle; states={states()}",
            )
            self.assertEqual(
                states()[state_mark:].count("cancel"),
                1,
                f"cancel must be a single-shot event; states={states()[state_mark:]}",
            )
            cancel_seq = states()[state_mark:]
            cancel_pos = cancel_seq.index("cancel")
            self.assertLess(
                cancel_pos + 1,
                len(cancel_seq),
                f"cancel must be followed by idle; states={cancel_seq}",
            )
            self.assertEqual(
                cancel_seq[cancel_pos + 1],
                "idle",
                f"cancel must be followed immediately by idle; states={cancel_seq}",
            )
            self.assertEqual(states()[-1:], ["idle"])
            self.assertTrue(
                any(is_stationary(b) for b in bsplines[bspline_mark:]),
                "cancel did not publish a stationary emergency B-spline",
            )
            cancel_stop_idx = next(
                i
                for i in range(bspline_mark, len(bsplines))
                if is_stationary(bsplines[i])
            )
            self.assertTrue(
                bsplines[cancel_stop_idx].clear_trajectory,
                "cancel stop trajectory must request clearing the controller trajectory",
            )
            pump(0.8)
            self.assertFalse(
                any(
                    not is_stationary(b) for b in bsplines[bspline_mark:]
                ),
                "cancel left a moving trajectory after clearing the task",
            )

            # cancel 清空任务后应回到等待新目标状态，能重新接管新目标。
            goal2 = PoseStamped()
            goal2.header.frame_id = "world"
            goal2.header.stamp = node.get_clock().now().to_msg()
            goal2.pose.position.x = 4.0
            goal2.pose.position.z = 1.0
            goal2.pose.orientation.w = 1.0
            goal_pub.publish(goal2)
            self.assertTrue(
                pump_until(lambda: states()[-1:] == ["running"], 8.0),
                f"cancel did not return to waiting for a new target; states={states()}",
            )

            # pause 状态下取消：图中浅蓝路径 pause→cancel 必须保持有效，
            #   且 cancel 仍需单发一帧后紧跟 idle。
            control_pub.publish(String(data="pause"))
            self.assertTrue(
                pump_until(lambda: states()[-1:] == ["pause"], 5.0),
                f"second task did not pause; states={states()}",
            )
            pause_cancel_mark = len(states())
            control_pub.publish(String(data="cancel"))
            self.assertTrue(
                pump_until(
                    lambda: "cancel" in states()[pause_cancel_mark:]
                    and states()[-1:] == ["idle"],
                    6.0,
                ),
                f"pause->cancel did not return to idle; states={states()}",
            )
            pause_cancel_seq = states()[pause_cancel_mark:]
            self.assertEqual(
                pause_cancel_seq.count("cancel"),
                1,
                f"pause->cancel must be a single shot; states={pause_cancel_seq}",
            )
            pause_cancel_pos = pause_cancel_seq.index("cancel")
            self.assertLess(
                pause_cancel_pos + 1,
                len(pause_cancel_seq),
                f"pause->cancel must be followed by idle; states={pause_cancel_seq}",
            )
            self.assertEqual(
                pause_cancel_seq[pause_cancel_pos + 1],
                "idle",
                f"pause->cancel must be followed immediately by idle; states={pause_cancel_seq}",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
