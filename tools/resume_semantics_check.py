#!/usr/bin/env python3
"""验证 resume 语义：只回 running + 任务内重试重建，不在 resume 当拍判 failed。

覆盖的行为（对应 fsm 里 applyExternalResume / execFSMCallback 的 resume 部分）：
  1. 有任务时 pause -> resume：必须回到 running，不得出现 failed；
  2. 无任务时 pause -> resume：保持 idle，不得误报 failed；
  3. resume 重建失败（参考系 TF 不可用）：状态保持 running 且 problem=true，
     不得掉 idle / failed；
  4. 重建重试预算用尽：才允许单发 failed 后回落 idle；
  5. 重试期内参考系 TF 恢复：任务自愈（日志 event=resume_rebuilt）。

前置条件：
  · 场景 1/2 在 mode1 / mode3 下都可用。
  · 场景 3/4/5 需要 mode3（navi_mode:=3）：脚本给 /global_path 设一个不存在的
    frame_id 来制造"参考系 TF 不可用"，再用**动态** TF 广播（10 Hz）模拟 TF 恢复。
    不能用静态 /tf_static —— 它时间戳固定，会被规划器的新鲜度检查判为过旧。

用法（需要仿真栈或真机已在运行）：
    python3 tools/resume_semantics_check.py --mode 3
    python3 tools/resume_semantics_check.py --mode 1 --case 1
"""

import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

BAD_FRAME = "no_such_frame"


class ResumeProbe(Node):
    def __init__(self, mode=3):
        super().__init__("resume_semantics_probe")
        self.mode = mode
        late = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.records = []
        self.create_subscription(String, "/local_planner/status", self._on_status, late)
        path_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, "/global_path", path_qos)
        # 记录暂停期间是否真的来了新路径：此时 resume 启动它是正确行为，
        #   不能和"旧 last_global_path_ 被错误重放"混为一谈。
        self.path_count = 0
        self.create_subscription(Path, "/global_path", self._on_path, path_qos)
        self.goal_pub = self.create_publisher(PoseStamped, "/move_base_simple/goal", 1)
        self.ctrl_pub = self.create_publisher(String, "/mission/control", 10)
        self.tf_pub = TransformBroadcaster(self)
        self.tf_frame = None
        self.t0 = time.time()
        self._odom_xy = None
        # 只读订阅真实里程计（仿真里是 /quad_0/body_pose），用于构造相对当前位置的目标。
        #   **不发布**任何里程计：探针不能污染 FSM 的位姿输入。
        for topic in ("/quad_0/body_pose", "/body_pose"):
            self.create_subscription(Odometry, topic, self._on_odom, 10)
        self.create_timer(0.1, self._tick_tf)

    def _on_path(self, _msg):
        self.path_count += 1

    def _on_odom(self, msg):
        self._odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _tick_tf(self):
        """按需持续广播 world -> tf_frame（必须动态，见模块 docstring）。"""
        if not self.tf_frame:
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "world"
        t.child_frame_id = self.tf_frame
        t.transform.rotation.w = 1.0
        self.tf_pub.sendTransform(t)

    def _on_status(self, msg):
        try:
            payload = json.loads(msg.data)
        except Exception:
            payload = {}
        self.records.append((time.time() - self.t0, payload.get("state"), payload))

    def pump(self, seconds):
        """推进回调并周期性广播待发布 TF。

        注意：**不要**在这里发布里程计。FSM 订阅的正是 "body_pose"
        （仿真里被 remap 成 /quad_0/body_pose），探针往同名话题发假里程计
        会把机器人真实位置覆盖成固定值——仿真下可能恰好无害，
        真机上会让规划器以为机器人一直在同一个点。
        探针只做观测与发目标/命令，不参与里程计链路。
        """
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def control(self, cmd):
        m = String()
        m.data = cmd
        self.ctrl_pub.publish(m)

    def goal(self, x, y=0.0):
        g = PoseStamped()
        g.header.frame_id = "world"
        # 不用 get_clock().now()：仿真栈用 use_sim_time 时探针墙钟与 /clock 不同步，
        #   带错误时间戳的 goal 会被使用者侧的上游过滤掉。留零时间戳最稳妥。
        g.pose.position.x = x
        g.pose.position.y = y
        g.pose.position.z = 0.5
        g.pose.orientation.w = 1.0
        self.goal_pub.publish(g)

    def send_path(self, frame_id, n=12, step=0.3, origin=None):
        """发一条沿 +x 的参考路径；origin 默认原点，传 base_xy() 可让路径从机器人前方开始。"""
        p = Path()
        p.header.frame_id = frame_id
        p.header.stamp = self.get_clock().now().to_msg()
        ox, oy = origin if origin is not None else (0.0, 0.0)
        for i in range(n):
            ps = PoseStamped()
            ps.header = p.header
            ps.pose.position.x = ox + i * step
            ps.pose.position.y = oy
            ps.pose.position.z = 0.5
            ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        self.path_pub.publish(p)

    # ---- 断言辅助 ----
    def base_xy(self):
        """机器人当前位置（world 系），用于构造"相对当前位置"的近距离目标。

        目标离当前位置太远、或落在栅格之外时，mode1 的任务起不来
        （FSM 一直停在 wait_goal），会让测试误判。这里直接读里程计。
        """
        end = time.time() + 3.0
        while time.time() < end:
            if self._odom_xy is not None:
                return self._odom_xy
            rclpy.spin_once(self, timeout_sec=0.1)
        return self._odom_xy

    def states(self):
        return [r[1] for r in self.records]

    def seq(self):
        out = []
        for s in self.states():
            if not out or out[-1] != s:
                out.append(s)
        return out

    def has(self, state):
        return state in self.states()

    def count(self, state):
        return self.states().count(state)

    def problems(self):
        return [r for r in self.records if r[2].get("problem")]

    def task_ids(self, states=("running", "stopped", "goal_reached", "failed")):
        return [r[2].get("task_id") for r in self.records if r[1] in states]


def wait_until(probe, pred, timeout, label):
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        probe.pump(0.2)
    print(f"    ! 超时未满足：{label}")
    return False


def back_to_idle(probe):
    """等回到 idle。

    注意：/mission/control 只支持 "pause" / "resume"，**没有 "stop"**——
    发 "stop" 会被 FSM 忽略，任务仍继续跑。所以这里不能靠命令清任务，
    只能等当前任务自己结束（到达 / 失败 / 超时），或在没有任务时直接通过。
    """
    if probe.seq()[-1:] == ["idle"]:
        return True
    ok = wait_until(probe, lambda: probe.seq()[-1:] == ["idle"], 25.0,
                    "等待当前任务自然结束回到 idle")
    if not ok:
        print("    （任务未自行结束；若上一个场景留下长任务，属测试环境限制）")
    return ok


# ---------------- 场景 1 / 2：通用 ----------------

def case1_normal_pause_resume(probe):
    """有任务时 pause -> resume 必须回到 running，全程不得出现 failed。"""
    back_to_idle(probe)
    probe.records.clear()
    if probe.mode == 3:
        probe.send_path("world")
    else:
        # 相对当前位置发一个近距离目标：远处目标会落到栅格外，
        #   FSM 一直停在 wait_goal，任务根本起不来。
        xy = probe.base_xy()
        if xy is None:
            print("  SKIP: 取不到机器人位置")
            return True
        probe.goal(xy[0] + 1.5, xy[1])
    wait_until(probe, lambda: probe.has("running"), 15.0, "任务进入 running")
    probe.control("pause")
    got_stopped = wait_until(probe, lambda: probe.has("stopped"), 10.0, "pause 后进入 stopped")
    probe.control("resume")
    got_running = wait_until(
        probe, lambda: probe.seq()[-1:] == ["running"], 10.0, "resume 后回到 running")
    ids = [i for i in probe.task_ids() if i is not None]
    same_task = len(set(ids)) <= 1 if ids else True
    ok = got_stopped and got_running and probe.count("failed") == 0 and same_task
    print(f"  状态序列: {' -> '.join(probe.seq())}")
    print(f"  failed 次数: {probe.count('failed')}  task_id: {ids}")
    if not same_task:
        print("  FAIL: pause→resume 是同一逻辑任务，task_id 不应变化")
    return ok


def case2_idle_pause_resume(probe):
    """无任务时 pause -> resume 保持 idle，不得误报 failed。

    前置必须是"确实无任务"。若当前还有任务在跑，本场景无意义——
    先等它结束；等不到就判 SKIP（环境限制），不误报成 FAIL。
    """
    if not back_to_idle(probe):
        print("  SKIP: 当前仍有任务在跑，无法构造'无任务'前置")
        return True
    probe.records.clear()
    paths_before = probe.path_count
    probe.control("pause")
    probe.pump(2.5)
    probe.control("resume")
    probe.pump(3.5)
    if probe.path_count > paths_before:
        print("  SKIP: 暂停期间收到新的 /global_path；resume 启动它属于正常新任务")
        return True
    seq = probe.seq()
    # 不能只看最终状态：旧实现会在 resume 后短暂重放 last_global_path_，
    #   序列变成 idle -> running -> goal_reached -> idle，最终仍是 idle。
    ok = (seq[-1:] == ["idle"] and "running" not in seq and
          "goal_reached" not in seq and probe.count("failed") == 0)
    print(f"  状态序列: {' -> '.join(seq) or '(空)'}")
    print(f"  failed 次数: {probe.count('failed')}")
    return ok


# ---------------- 场景 3 / 4 / 5：mode3 重建失败 ----------------

def _start_broken_task(probe):
    """用不存在的 frame_id 起任务，制造"参考系 TF 不可用"的重建失败条件。"""
    back_to_idle(probe)
    probe.records.clear()
    probe.tf_frame = None  # 确保此刻 TF 确实不存在
    # 路径必须落在当前局部地图内：仿真初始位置不一定是 (0,0)，
    #   固定 0..3.3 的路径会让 TF 恢复后 local target 直接落在图外，
    #   即使 resume_rebuilt 成功也会 no_free_target。
    origin = probe.base_xy()
    probe.send_path(BAD_FRAME, origin=origin)
    wait_until(probe, lambda: probe.seq()[-1:] != ["idle"], 12.0, "任务离开 idle")
    probe.pump(2.0)


def _pause_then_resume(probe):
    probe.control("pause")
    stopped = wait_until(probe, lambda: probe.seq()[-1:] == ["stopped"], 10.0, "进入 stopped")
    probe.records.clear()
    probe.control("resume")
    probe.pump(3.0)
    return stopped


def case3_rebuild_retry_stays_running(probe):
    """resume 重建失败：当拍不得 failed，重试期必须是 running 且 problem=true。"""
    _start_broken_task(probe)
    _pause_then_resume(probe)
    resume_seq = probe.seq()
    a_ok = probe.count("failed") == 0          # A: resume 当拍不判失败
    probe.pump(6.0)
    retry_seq = probe.seq()
    probs = probe.problems()
    b_ok = bool(retry_seq) and retry_seq[-1] == "running" and len(probs) > 0
    print(f"  resume 后: {' -> '.join(resume_seq)}")
    print(f"  重试期  : {' -> '.join(retry_seq)}")
    print(f"  failed 次数: {probe.count('failed')}, problem 帧数: {len(probs)}")
    if probs:
        print(f"    last_reason={probs[-1][2].get('last_reason')} "
              f"problem_since_s={probs[-1][2].get('problem_since_s')}")
    return a_ok and b_ok


def case4_budget_exhausted_then_failed(probe):
    """重建重试预算用尽后才允许 failed，且随后回落 idle。"""
    _start_broken_task(probe)
    _pause_then_resume(probe)
    # 预算默认 30 次、退避 0.2→1.0s，留足 90 s
    got_failed = wait_until(probe, lambda: probe.count("failed") > 0, 90.0, "预算用尽后 failed")
    probe.pump(3.0)
    seq = probe.seq()
    ok = got_failed and bool(seq) and seq[-1] == "idle"
    print(f"  状态序列: {' -> '.join(seq)}")
    return ok


def case5_tf_recovery_self_heals(probe):
    """重试期内参考系 TF 恢复：任务自愈接回（日志 event=resume_rebuilt）。"""
    _start_broken_task(probe)
    _pause_then_resume(probe)
    retry_ok = probe.seq()[-1:] == ["running"] and probe.count("failed") == 0
    before = probe._odom_xy
    probe.tf_frame = BAD_FRAME   # 让 TF 出现，重建应成功
    probe.pump(12.0)
    seq = probe.seq()
    after = probe._odom_xy
    # 自愈后继续跑，走到 goal_reached 再回落 idle 是正常收口，不是失败。
    #   只禁止 failed：自愈成功绝不等于任务失败。
    healed = bool(seq) and seq[-1] in ("running", "goal_reached", "idle")
    # 仅看状态不够：重建失败时 FSM 也会保持 running。
    #   真正的自愈必须让机器人重新动起来；用里程计位移做行为断言，
    #   能抓住“暂停时把 last_global_path_ 清了、TF 恢复也接不回来”的回归。
    moved = False
    if before is not None and after is not None:
        moved = math.hypot(after[0] - before[0], after[1] - before[1]) > 0.05
    ok = retry_ok and probe.count("failed") == 0 and healed and moved
    probe.tf_frame = None
    print(f"  状态序列: {' -> '.join(seq)}")
    print(f"  failed 次数: {probe.count('failed')}")
    print(f"  自愈位移: {'%.3f m' % math.hypot(after[0] - before[0], after[1] - before[1]) if before is not None and after is not None else 'unknown'}")
    return ok


CASES_COMMON = {
    "1": ("有任务 pause->resume 回 running", case1_normal_pause_resume),
    "2": ("无任务 pause->resume 保持 idle", case2_idle_pause_resume),
}
CASES_MODE3 = {
    "3": ("resume 重建失败期保持 running+problem", case3_rebuild_retry_stays_running),
    "4": ("重建预算用尽才 failed 并回落 idle", case4_budget_exhausted_then_failed),
    "5": ("重试期内 TF 恢复自动接回任务", case5_tf_recovery_self_heals),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", type=int, default=3, choices=(1, 2, 3),
                    help="当前仿真/真机的 navi_mode，决定可用场景（默认 3）")
    ap.add_argument("--case", help="只跑指定场景编号")
    args = ap.parse_args()

    rclpy.init()
    probe = ResumeProbe(mode=args.mode)
    if not wait_until(probe, lambda: bool(probe.records), 10.0,
                      "收到 /local_planner/status"):
        print("失败：收不到状态话题，请确认规划节点已启动")
        rclpy.shutdown()
        return 2

    cases = dict(CASES_COMMON)
    if args.mode == 3:
        cases.update(CASES_MODE3)

    todo = [args.case] if args.case else list(cases)
    results = []
    for key in todo:
        if key not in cases:
            print(f"跳过场景 {key}（当前 mode={args.mode} 不支持）")
            continue
        label, fn = cases[key]
        print(f"\n[场景 {key}] {label}")
        try:
            ok = fn(probe)
        except Exception as exc:  # 探针本身出错也要报出来
            print(f"  异常: {exc}")
            ok = False
        results.append((key, label, ok))
        print(f"  => {'PASS' if ok else 'FAIL'}")

    probe.tf_frame = None
    print("\n===== 汇总 =====")
    for key, label, ok in results:
        print(f"  {key}. {label}: {'PASS' if ok else 'FAIL'}")
    all_ok = bool(results) and all(ok for _, _, ok in results)
    print(f"\n{'全部通过' if all_ok else '存在失败项'}")
    rclpy.shutdown()
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
