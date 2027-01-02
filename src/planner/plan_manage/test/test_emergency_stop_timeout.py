"""急停超时兜底（fsm.emergency_stop_timeout）的启动测试。

场景：
  navi_mode=3，给一条 map 系参考路径，但**从不广播 map→world TF**。
  参考 TF 持续缺失 → 规划器进入 EMERGENCY_STOP（reference_tf_stop_）。
  本测试把 fsm.emergency_stop_timeout 覆盖为 2.0s，验证：
    - 急停不会无限停在 running+problem；
    - 超时且已停稳后，任务以 EMERGENCY_EXIT 收尾（failed），随后立即回落 idle；
    - 失败 JSON 的 msgs 里带 emergency_exit。

同时由 test_fsm_config.py 检查 common.yaml 的 30s 默认策略。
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
from nav_msgs.msg import Odometry, Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String


PATH_QOS = QoSProfile(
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
                "fsm.navi_mode": 3,
                "fsm.motion_enabled_default": True,
                # 本测试专用：把 30s 默认值缩到 2s，避免测试等 30 秒。
                "fsm.emergency_stop_timeout": 2.0,
            },
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription([
            planner,
            launch_testing.actions.ReadyToTest(),
            launch.actions.TimerAction(
                period=15.0,
                actions=[launch.actions.Shutdown(reason="emergency timeout test complete")],
            ),
        ]),
        {"planner": planner},
    )


class TestEmergencyStopTimeout(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_tf_timeout_becomes_failed_then_idle(self, proc_info, planner):
        proc_info.assertWaitForStartup(process=planner, timeout=10)
        node = rclpy.create_node("emergency_timeout_test", context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)

        odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
        path_pub = node.create_publisher(Path, "initial_path", PATH_QOS)
        statuses = []
        status_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(String, "/local_planner/status", statuses.append, status_qos)

        path = Path()
        path.header.frame_id = "map"
        for x in (0.0, 2.0):
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.pose.position.x = x
            pose.pose.position.z = 1.0
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

        try:
            def pump(seconds, send_path=False):
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    odom = Odometry()
                    odom.header.frame_id = "world"
                    odom.header.stamp = node.get_clock().now().to_msg()
                    odom.pose.pose.position.z = 1.0
                    odom.pose.pose.orientation.w = 1.0
                    odom_pub.publish(odom)
                    # 只在预热阶段发路径。failed→idle 之后如果继续周期重发同一条路径，
                    # 规划器会把它当成新任务重新拉起，导致测试误以为 failed 没有回落。
                    if send_path:
                        path.header.stamp = node.get_clock().now().to_msg()
                        path_pub.publish(path)
                    executor.spin_once(timeout_sec=0.04)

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

            # 先喂路径/里程计，让规划器进入“参考 TF 缺失”的急停流程。
            #   路径只在预热阶段发一次（之后不再重发），避免 failed 后又被当成新任务。
            pump(1.0, send_path=True)

            # 默认 30s 时这里会一直停在急停；测试覆盖为 2s 后应在数秒内 failed。
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline and "failed" not in states():
                pump(0.1)

            seq = states()
            self.assertIn("failed", seq,
                          f"emergency_stop_timeout=2.0 did not produce failed; states={seq}")
            self.assertNotIn("goal_reached", seq,
                             "TF missing must not be reported as goal_reached")

            failed_json = [
                json.loads(msg.data) for msg in statuses
                if '"state":"failed"' in msg.data
            ]
            self.assertTrue(failed_json, "failed status payload missing")
            self.assertIn("emergency_exit", failed_json[-1].get("msgs", []),
                          "failed reason should be emergency_exit")

            # 单发 failed 后清理完成，必须立即补发 idle；观察序列应为 failed -> idle。
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline and states()[-1:] != ["idle"]:
                pump(0.1)
            self.assertEqual(states()[-1:], ["idle"],
                             f"failed did not fall back to idle; states={states()}")
            seq = states()
            failed_pos = seq.index("failed")
            self.assertLess(
                failed_pos + 1,
                len(seq),
                f"failed must be followed by idle; states={seq}",
            )
            self.assertEqual(
                seq[failed_pos + 1],
                "idle",
                f"failed must be followed immediately by idle; states={seq}",
            )
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
