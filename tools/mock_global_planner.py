#!/usr/bin/env python3
"""Test-only mock global planner for degrade-path verification.

Subscribes /goal_3d and publishes /global_path. Modes via MOCK_MODE:
  success        从当前 /quad_0/body_pose 到目标发一条直线 Path
  timeout        只收到目标，不返回路径
  empty          返回空 Path
  wrong_endpoint 返回终点偏移 2m 的 Path

这不是生产节点，只用于 sim/launch 测试。
"""
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path

MODE = os.environ.get("MOCK_MODE", "success")
DELAY = float(os.environ.get("MOCK_DELAY", "0.2"))


class MockGlobalPlanner(Node):
    def __init__(self):
        super().__init__("mock_global_planner")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Path, "/global_path", qos)
        self.create_subscription(PoseStamped, "/goal_3d", self.on_goal, 10)
        self.create_subscription(Odometry, "/quad_0/body_pose", self.on_odom,
                                 qos_profile_sensor_data)
        self.odom = None
        self.timer = None
        self.goal_count = 0
        self.get_logger().info(f"mock_global_planner mode={MODE} delay={DELAY}")

    def on_odom(self, msg):
        self.odom = msg

    def on_goal(self, msg):
        self.get_logger().info(
            f"goal received: {msg.pose.position.x:.2f},{msg.pose.position.y:.2f}")
        self.goal_count += 1
        if MODE == "timeout":
            return
        if MODE == "original_timeout" and self.goal_count <= 2:
            return
        if self.timer is not None:
            self.timer.cancel()
        self.timer = self.create_timer(DELAY, lambda: self.publish_path(msg))

    def publish_path(self, goal_msg):
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = "world"
        if MODE == "empty":
            self.pub.publish(path)
            return
        if self.odom:
            sx = self.odom.pose.pose.position.x
            sy = self.odom.pose.pose.position.y
            sz = self.odom.pose.pose.position.z
        else:
            sx, sy, sz = 0.0, 0.0, 0.5
        gx = goal_msg.pose.position.x
        gy = goal_msg.pose.position.y
        if MODE == "wrong_endpoint":
            gx += 2.0
        for i in range(11):
            t = i / 10.0
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x = sx + (gx - sx) * t
            p.pose.position.y = sy + (gy - sy) * t
            p.pose.position.z = sz
            p.pose.orientation.w = 1.0
            path.poses.append(p)
        self.pub.publish(path)
        self.get_logger().info(f"published path {len(path.poses)} poses to {gx:.2f},{gy:.2f}")


def main():
    rclpy.init()
    node = MockGlobalPlanner()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
