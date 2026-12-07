#!/usr/bin/env python3
"""Publish a deterministic /global_path for terrain-speed interface tests.

The path is only a geometric stimulus for the terrain governor.  It is not a
claim that the local planner can climb the corresponding stairs.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--shape", choices=["flat", "slope", "step"], default="slope")
    parser.add_argument("--x0", type=float, default=-5.5)
    parser.add_argument("--y0", type=float, default=5.5)
    parser.add_argument("--z0", type=float, default=0.5)
    parser.add_argument("--length", type=float, default=3.0)
    parser.add_argument("--duration", type=float, default=2.0)
    args = parser.parse_args()

    rclpy.init()
    node = Node("terrain_speed_test_path")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(Path, "/global_path", qos)
    step = 0.25
    n = max(2, int(math.ceil(args.length / step)) + 1)
    pts = []
    for i in range(n):
        x = args.x0 + i * step
        z = args.z0
        if args.shape == "slope":
            # 0.24 slope after the first 1.0 m
            z += max(0.0, x - (args.x0 + 1.0)) * 0.24
        elif args.shape == "step":
            z += 0.16 if x >= args.x0 + 1.5 else 0.0
        pts.append((x, args.y0, z))
    deadline = time.monotonic() + max(0.5, args.duration)
    while rclpy.ok() and time.monotonic() < deadline:
        path = Path()
        path.header.stamp = node.get_clock().now().to_msg()
        path.header.frame_id = "world"
        for x, y, z in pts:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = z
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        pub.publish(path)
        rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
