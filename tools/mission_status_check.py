#!/usr/bin/env python3
"""任务状态机（/local_planner/status）运行时验证。

验证目标（与 scan_replan_fsm.cpp::updatePlannerStatus 的设计对齐）：
  ① idle → running       ：下发目标后进入 running
  ② running → goal_reached → idle ：到达后先单发 goal_reached，再回落 idle
  ③ running → stopped    ：/mission/control=pause
  ④ stopped → running    ：/mission/control=resume 且能重建目标（三模式统一）
  ⑤ running → failed     ：目标不可达 + 连续失败用尽（单发一次）

用法（脚本已加可执行权限，可直接运行）：
  ./tools/mission_status_check.py                     # 默认 --check reach
  ./tools/mission_status_check.py --check pause_resume --mode 1
  ./tools/mission_status_check.py --check failed

前置：仿真栈已拉起（run.launch.py is_real_world:=false ...），且本脚本
      与栈在同一个 ROS_DOMAIN_ID 下。
"""

import argparse
import json
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class StatusProbe(Node):
    def __init__(self):
        super().__init__("mission_status_probe")
        self.statuses = []          # [(t, state, json_obj)]
        self.lock = threading.Lock()

        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/local_planner/status", self._on_status, qos)
        self.create_subscription(String, "/local_planner/diagnostics", self._on_diag, qos)

        self.goal_pub = self.create_publisher(PoseStamped, "/move_base_simple/goal", 1)
        self.path_pub = self.create_publisher(Path, "/global_path", 10)
        self.mission_pub = self.create_publisher(String, "/mission/control", 10)

    def _on_status(self, msg):
        try:
            obj = json.loads(msg.data)
        except Exception:
            obj = {"state": msg.data}
        with self.lock:
            self.statuses.append((time.monotonic(), obj.get("state", ""), obj))

    def _on_diag(self, _msg):
        pass

    def states(self):
        with self.lock:
            return [s for _, s, _ in self.statuses]

    def last(self):
        with self.lock:
            return self.statuses[-1] if self.statuses else None

    def saw(self, state):
        return state in self.states()

    def wait_for(self, state, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if state in self.states():
                return True
        return False

    def wait_until(self, pred, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if pred(self):
                return True
        return False

    def pump(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

    def send_goal(self, x, y, z=0.5):
        msg = PoseStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)

    def send_path(self, pts):
        path = Path()
        path.header.frame_id = "world"
        path.header.stamp = self.get_clock().now().to_msg()
        for (x, y, z) in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.position.z = z
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    def mission(self, cmd):
        msg = String()
        msg.data = cmd
        self.mission_pub.publish(msg)

    def print_trace(self):
        prev = None
        for t, s, obj in self.statuses:
            if s != prev:
                extra = ""
                if obj.get("problem"):
                    extra = f" problem=true since={obj.get('problem_since_s', 0):.1f}s"
                if obj.get("last_reason"):
                    extra += f" reason={obj['last_reason']}"
                print(f"    t={t - self.statuses[0][0]:6.2f}s  {s}{extra}")
                prev = s


def check_reach(probe, args):
    """idle → running → goal_reached → idle"""
    print("  ① 等 idle 基线")
    probe.pump(1.0)
    # 空地图场景：起点附近挑一个 2 m 外的目标
    goal = (args.goal_x, args.goal_y)
    print(f"  ② 下发目标 {goal}，等 running")
    probe.send_goal(goal[0], goal[1])
    if not probe.wait_for("running", 10.0):
        print("     FAIL: 10s 内未进入 running")
        return False
    print("     OK: running")
    print(f"  ③ 等 goal_reached（{args.timeout}s）")
    if not probe.wait_for("goal_reached", args.timeout):
        print("     FAIL: 未上报 goal_reached")
        return False
    print("     OK: goal_reached")
    print("  ④ 等回到 idle（单发后应回落）")
    if not probe.wait_until(lambda p: p.last() and p.last()[1] == "idle", 10.0):
        print("     FAIL: goal_reached 之后未回落 idle")
        return False
    print("     OK: idle")
    return True


def check_pause_resume(probe, args):
    """running → stopped → running"""
    goal = (args.goal_x, args.goal_y)
    print(f"  ① 下发目标 {goal}，等 running")
    probe.send_goal(goal[0], goal[1])
    if not probe.wait_for("running", 10.0):
        print("     FAIL: 未进入 running")
        return False
    print("     OK: running")
    probe.pump(1.0)

    print("  ② 发 pause，等 stopped")
    probe.mission("pause")
    if not probe.wait_for("stopped", 10.0):
        print("     FAIL: 未进入 stopped")
        return False
    print("     OK: stopped")
    probe.pump(1.5)

    print("  ③ 发 resume，等 running（真正能继续原任务）")
    probe.mission("resume")
    if not probe.wait_for("running", 15.0):
        print("     FAIL: resume 后未回到 running（可能回落到 idle）")
        return False
    # 确认是真的 running 而不是 stopped 之后立刻又掉回
    probe.pump(2.0)
    st = probe.last()[1]
    if st != "running":
        print(f"     FAIL: resume 后状态回落为 {st}")
        return False
    print("     OK: running（恢复成功）")

    print(f"  ④ 等到达（{args.timeout}s）")
    ok = probe.wait_for("goal_reached", args.timeout)
    print("     OK: goal_reached" if ok else "     WARN: 未在超时内到达终点")
    return True


def check_failed(probe, args):
    """running → failed → idle（目标不可达 + 连续失败用尽）"""
    print("  ① 下发一个不可达目标（墙内）")
    probe.send_goal(args.goal_x, args.goal_y)
    if not probe.wait_for("running", 10.0):
        print("     FAIL: 未进入 running")
        return False
    print("     OK: running")
    print(f"  ② 等 failed（{args.timeout}s；需要连续失败用尽）")
    if not probe.wait_for("failed", args.timeout):
        print("     FAIL: 未上报 failed")
        print("           可能原因：目标被降级成可达点（属正常完成），或失败预算未用尽")
        return False
    msgs = probe.last()[2].get("msgs", [])
    print(f"     OK: failed  msgs={msgs}")
    print("  ③ 等回落 idle（failed 是单发）")
    if not probe.wait_until(lambda p: p.last() and p.last()[1] == "idle", 10.0):
        print("     FAIL: failed 之后未回落 idle")
        return False
    print("     OK: idle")
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", default="reach",
                    choices=["reach", "pause_resume", "failed"])
    ap.add_argument("--mode", type=int, default="1", help="仅记录用")
    ap.add_argument("--goal-x", type=float, default=-5.5)
    ap.add_argument("--goal-y", type=float, default=3.5)
    ap.add_argument("--timeout", type=float, default=60.0)
    args, _ = ap.parse_known_args()

    rclpy.init()
    probe = StatusProbe()
    try:
        print(f"== 检查 {args.check} ==")
        fn = {"reach": check_reach,
              "pause_resume": check_pause_resume,
              "failed": check_failed}[args.check]
        ok = fn(probe, args)
        print("== 状态迁移轨迹 ==")
        probe.print_trace()
        print("RESULT:", "PASS" if ok else "FAIL")
        return 0 if ok else 1
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
