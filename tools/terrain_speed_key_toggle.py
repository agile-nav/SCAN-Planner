#!/usr/bin/env python3
"""Publish a short Bool sequence for the terrain-speed remote-key debounce test."""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("values", nargs="+", choices=["true", "false"])
    parser.add_argument("--interval", type=float, default=0.05)
    args = parser.parse_args()
    rclpy.init()
    node = Node("terrain_speed_key_toggle")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(Bool, "/planning/terrain_speed_enable", qos)
    # wait for discovery
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    for value in args.values:
        msg = Bool()
        msg.data = value == "true"
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.01)
        time.sleep(max(0.0, args.interval))
    # keep the publisher alive long enough for the transient-local sample
    end = time.monotonic() + 0.2
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
