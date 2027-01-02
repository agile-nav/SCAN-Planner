"""FSM 最终到点契约：只接受与当前最终目标和当前轨迹匹配的 GoalArrival。

只启动 scan_planner_node（mode1），测试端扮演"外部世界 + 控制器"：
  1. 发布一个目标与里程计，等 FSM 发布 FinalGoal 和局部轨迹；
  2. 先用错误的 goal_id / traj_id 发布 GoalArrival，FSM 不得报 goal_reached；
  3. 再用当前 goal_id + 当前局部轨迹 traj_id 发布 GoalArrival，FSM 应报 goal_reached，
     并在清理后紧跟一帧 idle。

运行：
  colcon test --packages-select scan_planner --ctest-args -R planner_final_goal_contract
"""

import json
import math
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
from scan_planner_msgs.msg import Bspline, FinalGoal, GoalArrival
from std_msgs.msg import String


GOAL_QOS = QoSProfile(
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
                    period=18.0,
                    actions=[launch.actions.Shutdown(reason="planner final-goal contract test complete")],
                ),
            ]
        ),
        {"planner": planner},
    )


class TestPlannerFinalGoalContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_rejects_wrong_ack_then_accepts_matching_ack(self, proc_info, planner):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        node = rclpy.create_node("planner_final_goal_contract_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        goal_pub = node.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        ack_pub = node.create_publisher(GoalArrival, "planning/goal_arrived", 10)
        goal_contexts = []
        bsplines = []
        statuses = []
        node.create_subscription(FinalGoal, "planning/final_goal", goal_contexts.append, GOAL_QOS)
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

        def latest_valid_goal():
            for msg in reversed(goal_contexts):
                if msg.valid:
                    return msg
            return None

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

        def saw_goal_reached():
            return any('"goal_reached"' in msg.data for msg in statuses)

        def make_ack(goal_id, traj_id):
            ack = GoalArrival()
            ack.goal_id = goal_id
            ack.traj_id = traj_id
            ack.stamp = node.get_clock().now().to_msg()
            return ack

        def has_no_spatial_progress(msg):
            if not msg.pos_pts:
                return True
            p0 = msg.pos_pts[0]
            return all(
                math.hypot(p.x - p0.x, p.y - p0.y) < 1e-4 and abs(p.z - p0.z) < 1e-4
                for p in msg.pos_pts
            )

        try:
            # 先喂里程计，再下发一个 2m 外的目标
            pump(0.5)
            goal = PoseStamped()
            goal.header.frame_id = "world"
            goal.header.stamp = node.get_clock().now().to_msg()
            goal.pose.position.x = 2.0
            goal.pose.position.y = 0.0
            goal.pose.position.z = 1.0
            goal.pose.orientation.w = 1.0
            # 节点刚启动时 DDS 发现可能晚于测试进程就绪；周期重发同一目标，
            # 直到 FSM 真正接管并发出 FinalGoal + 局部轨迹。
            deadline = time.monotonic() + 8.0
            next_goal_publish = 0.0
            accepted_goal = False
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_goal_publish:
                    goal_pub.publish(goal)
                    next_goal_publish = now + 0.5
                pump(0.05)
                if latest_valid_goal() is not None and len(bsplines) > 0:
                    accepted_goal = True
                    break
            self.assertTrue(
                accepted_goal,
                "planner did not accept the target / publish FinalGoal and a local trajectory",
            )
            valid_goal = latest_valid_goal()
            self.assertIsNotNone(valid_goal)
            # 确认当前状态仍是 running，尚未误报到达
            self.assertFalse(saw_goal_reached(),
                             "task must not be goal_reached before any controller confirmation")

            # 错误 goal_id / traj_id 均不得被接受
            bad_goal_ack = make_ack(valid_goal.goal_id + 1000, bsplines[-1].traj_id)
            ack_pub.publish(bad_goal_ack)
            pump(0.4)
            self.assertFalse(saw_goal_reached(), "FSM accepted an ack with a wrong goal_id")

            bad_traj_ack = make_ack(valid_goal.goal_id, bsplines[-1].traj_id + 1000)
            ack_pub.publish(bad_traj_ack)
            pump(0.4)
            self.assertFalse(saw_goal_reached(), "FSM accepted an ack with a wrong traj_id")

            # 用当前上下文 + 当前已发布轨迹的 id 反复发送，直到状态机接受
            deadline = time.monotonic() + 5.0
            accepted = False
            while time.monotonic() < deadline:
                pump(0.05)
                current_goal = latest_valid_goal()
                if current_goal is not None and bsplines and not saw_goal_reached():
                    ack_pub.publish(make_ack(current_goal.goal_id, bsplines[-1].traj_id))
                if saw_goal_reached():
                    accepted = True
                    break
            self.assertTrue(
                accepted,
                "FSM did not report goal_reached for a matching controller GoalArrival; "
                f"goals={[(g.goal_id, g.valid) for g in goal_contexts[-3:]]}, "
                f"traj_ids={[b.traj_id for b in bsplines[-3:]]}",
            )
            # 单发 goal_reached 发出后，清理完成即补 idle；中间不得插入 running。
            self.assertTrue(
                pump_until(lambda: states()[-1:] == ["idle"], 1.0),
                f"goal_reached did not fall back to idle; states={states()}",
            )
            seq = states()
            reached_pos = max(i for i, state in enumerate(seq) if state == "goal_reached")
            self.assertLess(
                reached_pos + 1,
                len(seq),
                f"goal_reached must be followed by idle; states={seq}",
            )
            self.assertEqual(
                seq[reached_pos + 1],
                "idle",
                f"goal_reached must be followed immediately by idle; states={seq}",
            )

            # 【回归】本次不再发 GoalArrival：把目标设在机器人当前位置 0.1m 内。
            #   旧的"里程计距离 + 速度 + 去抖"判据会在约 1s 后自行报 goal_reached；
            #   新实现必须一直保持未到达（由控制器负责最终确认）。
            old_goal_id = valid_goal.goal_id
            status_mark = len(statuses)
            near_bspline_mark = len(bsplines)
            goal2 = PoseStamped()
            goal2.header.frame_id = "world"
            goal2.header.stamp = node.get_clock().now().to_msg()
            goal2.pose.position.x = 0.05
            goal2.pose.position.y = 0.0
            goal2.pose.position.z = 1.0
            goal2.pose.orientation.w = 1.0
            goal_pub.publish(goal2)
            self.assertTrue(
                pump_until(
                    lambda: any(
                        msg.valid and msg.goal_id != old_goal_id and msg.goal.x < 0.2
                        for msg in goal_contexts
                    ),
                    5.0,
                ),
                "planner did not accept the near robot target for the no-controller regression",
            )
            pump(2.5)
            self.assertFalse(
                any('"goal_reached"' in msg.data for msg in statuses[status_mark:]),
                "FSM still reports goal_reached from odometry alone (physical arrival path not removed)",
            )
            near_goal = latest_valid_goal()
            self.assertIsNotNone(near_goal)
            new_bsplines = bsplines[near_bspline_mark:]
            self.assertFalse(
                any(
                    b.goal_id == near_goal.goal_id and has_no_spatial_progress(b)
                    for b in new_bsplines
                ),
                "FSM sent a stationary placeholder B-spline for final CLOSE_TO_GOAL",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
