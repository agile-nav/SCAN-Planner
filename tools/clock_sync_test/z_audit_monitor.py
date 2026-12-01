#!/usr/bin/env python3
"""Stop the z-audit recorder when the navigation run is over.

The operator only starts navigation; this monitor watches the planner and
mission status.  It stops when:

  * the mission reaches succeeded/failed/canceled, or
  * a run has started and then had no active motion/planning for 25 s, or
  * the maximum duration is reached.

Exit code 0 means "stop recording normally"; 2 means timeout.
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

TERMINAL = {"succeeded", "failed", "canceled", "cancelled", "error"}


def parse_state(text):
    try:
        obj = json.loads(text)
    except Exception:
        return str(text).strip().lower()
    for key in ("state", "status", "mission_state", "result"):
        value = obj.get(key)
        if isinstance(value, str):
            return value.strip().lower()
    return ""


class Monitor(Node):
    def __init__(self, max_seconds, idle_seconds):
        super().__init__("z_audit_monitor")
        self.max_seconds = max_seconds
        self.idle_seconds = idle_seconds
        self.start = time.monotonic()
        self.last_active = self.start
        self.seen_active = False
        self.seen_motion = False
        self.mission_done = False
        self.motion_enabled = None
        self.status = ""
        self.mission = ""
        self.stop_reason = ""

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 20)
        self.create_subscription(Bool, "/motion_enabled", self.on_enabled, 10)
        self.create_subscription(String, "/local_planner/status", self.on_status, 10)
        self.create_subscription(String, "/mission/status", self.on_mission, 10)
        self.create_timer(1.0, self.tick)

    def on_cmd(self, msg):
        speed = math.hypot(msg.linear.x, msg.linear.y)
        if speed > 0.05:
            self.seen_motion = True
            self.seen_active = True
            self.last_active = time.monotonic()

    def on_enabled(self, msg):
        self.motion_enabled = bool(msg.data)

    def on_status(self, msg):
        self.status = parse_state(msg.data)
        if self.status in ("running", "replanning", "planning"):
            self.seen_active = True
            self.last_active = time.monotonic()

    def on_mission(self, msg):
        self.mission = parse_state(msg.data)
        if self.mission in TERMINAL:
            self.mission_done = True

    def tick(self):
        now = time.monotonic()
        elapsed = now - self.start
        if self.mission_done:
            self.stop_reason = f"mission={self.mission}"
            raise SystemExit(0)
        if elapsed >= self.max_seconds:
            self.stop_reason = f"max_duration={self.max_seconds}s"
            raise SystemExit(2)
        # 已经动过/规划过，随后长时间没有 cmd_vel 和 running，认为本次任务结束。
        if self.seen_active and now - self.last_active >= self.idle_seconds:
            self.stop_reason = (
                f"idle={now - self.last_active:.1f}s status={self.status!r} "
                f"motion_enabled={self.motion_enabled}"
            )
            raise SystemExit(0)
        if int(elapsed) % 30 == 0:
            self.get_logger().info(
                f"recording {elapsed:.0f}s status={self.status!r} "
                f"mission={self.mission!r} motion_enabled={self.motion_enabled}"
            )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--max-seconds", type=float, default=900.0)
    ap.add_argument("--idle-seconds", type=float, default=25.0)
    args, _ = ap.parse_known_args()
    rclpy.init()
    node = Monitor(args.max_seconds, args.idle_seconds)
    try:
        rclpy.spin(node)
    except SystemExit as exc:
        node.get_logger().warn(f"stop recording: {node.stop_reason}")
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
