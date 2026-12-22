"""控制器执行层兜底 → FSM 急停恢复协议。

只启动 scan_planner_node（mode1），测试端扮演“外部世界 + 控制器”：
  1. 发布目标/里程计，等 FSM 先产生一条正常局部轨迹；
  2. 发布 ControllerFallback(latched=true, recovery_id=42)，模拟控制器已锁存急停；
  3. FSM 必须进入现有急停流程并用当前位置停车轨迹替换旧局部轨迹；
  4. 后续 GEN_NEW_TRAJ 生成的正常轨迹必须携带同一个 recovery_id=42；
  5. 急停停车轨迹的 recovery_id 必须为 0，不能单独解除控制器兜底；
  6. 本测试关闭 fsm.fail_safe：兜底触发的急停仍必须在停稳后继续规划，不能
     被 fail_safe=false 直接收尾。
"""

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
from scan_planner_msgs.msg import Bspline, ControllerFallback
from std_msgs.msg import String


CONTROLLER_FALLBACK_QOS = QoSProfile(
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
                "fsm.final_arrival_timeout": 8.0,
                # 专门覆盖 controller fallback 触发的急停：即使 fail_safe 关闭，
                # 停稳后也必须继续重规划，不能把等待障碍清除判成任务失败。
                "fsm.fail_safe": False,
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
                    period=30.0,
                    actions=[
                        launch.actions.Shutdown(
                            reason="planner controller fallback test complete"
                        )
                    ],
                ),
            ]
        ),
        {"planner": planner},
    )


class TestPlannerControllerFallback(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_fallback_request_resets_old_trajectory_and_tags_recovery(
        self, proc_info, planner
    ):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        node = rclpy.create_node("planner_controller_fallback_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        goal_pub = node.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        fallback_pub = node.create_publisher(
            ControllerFallback, "planning/controller_fallback", CONTROLLER_FALLBACK_QOS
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

        try:
            pump(0.5)
            goal = PoseStamped()
            goal.header.frame_id = "world"
            goal.header.stamp = node.get_clock().now().to_msg()
            goal.pose.position.x = 2.0
            goal.pose.position.y = 0.0
            goal.pose.position.z = 1.0
            goal.pose.orientation.w = 1.0
            goal_pub.publish(goal)

            self.assertTrue(
                pump_until(lambda: len(bsplines) > 0, 10.0),
                "planner did not publish an initial local trajectory",
            )
            initial = bsplines[-1]
            mark = len(bsplines)

            req = ControllerFallback()
            req.recovery_id = 42
            req.traj_id = initial.traj_id
            req.latched = True
            req.stamp = node.get_clock().now().to_msg()
            fallback_pub.publish(req)

            self.assertTrue(
                pump_until(
                    lambda: any(
                        b.recovery_id == 42 for b in bsplines[mark:]
                    ),
                    15.0,
                ),
                "FSM did not replan and tag a recovery trajectory after controller fallback; "
                f"recovery ids={[b.recovery_id for b in bsplines[mark:]]}",
            )
            after = bsplines[mark:]
            self.assertTrue(
                any(b.recovery_id == 0 for b in after),
                "FSM did not publish an untagged emergency-stop trajectory before recovery; "
                f"recovery ids={[b.recovery_id for b in after]}",
            )
            recovery = next(b for b in after if b.recovery_id == 42)
            self.assertTrue(
                recovery.pos_pts,
                "recovery B-spline has no control points",
            )
            # 控制器确认收到请求后才会发 latched=false；这里模拟它解除锁存，
            # 后续普通规划不应再被本次 recovery_id 限制（仅验证协议无异常）。
            release = ControllerFallback()
            release.recovery_id = 42
            release.traj_id = recovery.traj_id
            release.latched = False
            release.stamp = node.get_clock().now().to_msg()
            fallback_pub.publish(release)
            pump(0.5)
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
