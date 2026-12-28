"""FSM 侧后继缺失兜底截止点。

只启动 scan_planner_node（mode1），测试端扮演“外部世界”：
  1. 发布目标/里程计，等 FSM 发布初始局部轨迹；
  2. 增大 thresh_no_replan，禁止 EXEC 正常替换轨迹；
  3. 模拟机器人沿轨迹前进；当剩余弧长不足安全停车距离时，FSM 应自行
     进入 EMERGENCY_STOP 并发布原地静止急停 B 样条；
  4. 机器人停稳后，即使 fail_safe=false，兜底急停也必须继续重规划出新的；
  5. 整个截止点判断与急停触发都由 FSM 自己完成。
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
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scan_planner_msgs.msg import Bspline
from std_msgs.msg import String
import os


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
                "fsm.fail_safe": False,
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
                            reason="planner fallback stop test complete"
                        )
                    ],
                ),
            ]
        ),
        {"planner": planner},
    )


class TestPlannerFallbackStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_fsm_fallback_deadline_enters_emergency_and_recovers(
        self, proc_info, planner
    ):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        node = rclpy.create_node("planner_fallback_stop_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        goal_pub = node.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        bsplines = []
        diagnostics = []
        node.create_subscription(Bspline, "planning/bspline", bsplines.append, 10)
        diag_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            String, "local_planner/diagnostics", diagnostics.append, diag_qos
        )

        def make_odom(x: float, vx: float):
            odom = Odometry()
            odom.header.frame_id = "world"
            odom.header.stamp = node.get_clock().now().to_msg()
            odom.pose.pose.position.x = x
            odom.pose.pose.position.z = 1.0
            odom.pose.pose.orientation.w = 1.0
            odom.twist.twist.linear.x = vx
            return odom

        def pump(seconds: float, x: float, vx: float):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                odom_pub.publish(make_odom(x, vx))
                executor.spin_once(timeout_sec=0.02)

        def pump_until(predicate, timeout: float, x: float, vx: float):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                odom_pub.publish(make_odom(x, vx))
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

        try:
            pump(0.5, 0.0, 0.0)
            goal = PoseStamped()
            goal.header.frame_id = "world"
            goal.header.stamp = node.get_clock().now().to_msg()
            goal.pose.position.x = 5.0
            goal.pose.position.y = 0.0
            goal.pose.position.z = 1.0
            goal.pose.orientation.w = 1.0
            goal_pub.publish(goal)

            self.assertTrue(
                pump_until(lambda: len(bsplines) > 0, 10.0, 0.0, 0.0),
                "planner did not publish an initial local trajectory",
            )
            initial = bsplines[-1]
            self.assertFalse(
                is_stationary(initial),
                "initial local trajectory unexpectedly stationary",
            )
            self.assertFalse(
                initial.final_segment,
                "mode1 initial trajectory with far goal should not be final segment",
            )
            mark = len(bsplines)

            # 机器人沿 +x 方向移动；thresh_no_replan 抑制正常替换，只靠 FSM 自己
            # 检测剩余弧长不足安全停车距离。
            drive_start = time.monotonic()
            stop_found = False
            x_now = 0.0
            while time.monotonic() - drive_start < 8.0:
                # 限制模拟位置，避免 FSM 恰好被调度延迟时假机器人冲过局部目标，
                # 让测试变量只剩下“是否触发兜底”，而不是后续远点规划是否成功。
                x_now = min(0.8 * (time.monotonic() - drive_start), 2.7)
                odom_pub.publish(make_odom(x_now, 0.8))
                executor.spin_once(timeout_sec=0.02)
                stop_idx_candidates = [
                    i
                    for i, b in enumerate(bsplines)
                    if i >= mark and is_stationary(b)
                ]
                if stop_idx_candidates:
                    stop_found = True
                    stop_idx = stop_idx_candidates[0]
                    break
            self.assertTrue(
                stop_found,
                "FSM did not publish a stationary emergency-stop B-spline at the "
                "fallback deadline",
            )

            self.assertTrue(
                pump_until(
                    lambda: any(
                        json.loads(d.data).get("last_reason") == "fallback_stop"
                        for d in diagnostics
                    ),
                    3.0,
                    x_now,
                    0.0,
                ),
                "diagnostics did not report fallback_stop reason",
            )

            # 停稳后即使 fsm.fail_safe=false，FSM 也必须继续重新规划出正常轨迹。
            self.assertTrue(
                pump_until(
                    lambda: any(
                        (not is_stationary(b)) for b in bsplines[stop_idx + 1 :]
                    ),
                    15.0,
                    x_now,
                    0.0,
                ),
                "FSM did not replan after FSM-side fallback emergency stop",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
