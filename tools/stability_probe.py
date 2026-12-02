#!/usr/bin/env python3
# ============================================================================
# 文件：tools/stability_probe.py
#
# 【这个文件是干什么的】
#   室内平地/楼梯局部规划稳定性验证的“只读探针 + 离线判分器”。
#   它不发布任何控制话题，不改变规划器行为；真机上只订阅、只写文件。
#
# 【两个子命令】
#   record  ：订阅 /local_planner/status 与 /local_planner/diagnostics，
#             把每一帧 JSON 追加成 JSONL（带本地墙钟）。默认追加、不覆盖，
#             每次启动写一条 session 标记。数据量很小：
#             状态是“变化即发 + 1 Hz 心跳”，诊断是 1 Hz。
#   report  ：读取 run.log（可选）+ status.jsonl（必需）+ diagnostics.jsonl（可选），
#             按 task_id 给每个任务判分，输出 per_task.csv / summary.md。
#   selftest：用合成数据跑一遍判分逻辑，不需要 ROS，也不接触真机。
#
# 【判分口径（尽量简单）】
#   result       = error > success > failed > interrupted
#                  · error       出现 state=error 或 latched=true
#                  · success     本任务内 reached_events 增量 >= 1
#                  · failed      本任务内 fail_events 增量 >= 1
#                  · interrupted 录制结束时任务仍未终结（人工停/被杀/超时未收尾）
#   success_class= truncated（日志里有 goal_truncated）> degraded（degrade 增量 > 0）
#                  > pure
#   成功率只报三个数：总成功率、严格成功率（pure）、失败原因 Top-N。
#
# 【为什么按 task_id 分组】
#   /local_planner/status 的 task_id 只在“新目标/新路径被真正接管”时 +1，
#   reached_events / fail_events / degrade / backup 都是进程内累计值，
#   两个任务之间做差就是单个任务的结果；failed/goal_reached 是单发帧，
#   即使录漏了那一帧，下一条心跳里的粘性字段仍能归因。
#
# 【本分支没有楼梯限速】
#   这个基线版本没有 terrain speed governor，平地与楼梯用同一套
#   manager.max_vel / max_acc；因此本工具不做“平地/楼梯限速”判定，
#   scene / terrain 只是人工填的场景标签，仅用于分组统计。
#
# 【用法】
#   # 一键：录制 -> Ctrl-C -> 自动判分（推荐）
#   python3 tools/stability_probe.py run --dir runs/a \
#       --scene corridor --terrain flat
#
#   # 分步（可选）
#   python3 tools/stability_probe.py record --out runs/a/status.jsonl
#   python3 tools/stability_probe.py report \
#       --log runs/a/run.log --status runs/a/status.jsonl \
#       --scene corridor --terrain flat --out runs/a/report
#   python3 tools/stability_probe.py selftest
# ============================================================================
"""Read-only stability probe and offline success-rate report for SCAN-Planner."""

from __future__ import annotations

import argparse
import csv
import json
import math
import socket
import sys
import tempfile
import time
from collections import Counter
from pathlib import Path

TOOL_DIR = Path(__file__).resolve().parent
STATUS_TOPIC = "/local_planner/status"
DIAG_TOPIC = "/local_planner/diagnostics"

COUNTER_KEYS = ("reached_events", "fail_events", "degrade", "backup", "replan_fail", "rid")
TERMINAL_STATES = ("goal_reached", "failed", "error")
RUN_EVENT_NAMES = (
    "mission_done",
    "mission_failed",
    "goal_degraded",
    "goal_truncated",
    "goal_unreachable",
    "stuck_retry",
    "emergency_timeout",
    "backup_start",
    "backup_short",
    "global_replan_request",
    "replan_failed",
    "close_to_goal_wait_timeout",
)


# ---------------------------------------------------------------------------
# 基础读取
# ---------------------------------------------------------------------------
def _as_int(value, default=0):
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def _as_float(value, default=0.0):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) else default


def iter_jsonl(path):
    """逐行读 JSONL；坏行直接跳过，不让一条脏数据毁掉整份报告。"""
    with Path(path).open("r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(obj, dict):
                yield obj


def _payload(obj, kind):
    """兼容两种写法：本工具写的 {kind,data}，以及直接落盘的 status JSON。"""
    if obj.get("kind") not in (None, kind):
        return None
    data = obj.get("data")
    if isinstance(data, dict):
        return data
    if isinstance(obj.get("state"), str):
        return obj
    return None


def load_frames(path, kind):
    frames = []
    for obj in iter_jsonl(path):
        data = _payload(obj, kind)
        if data is None:
            continue
        frames.append({"t": _as_float(obj.get("t_wall", obj.get("t", 0.0))), "data": data})
    frames.sort(key=lambda item: item["t"])
    return frames


def load_stream(path):
    """读取 status 事件流：session 标记 + status 帧，按 t_wall 排序。

    t_ros 用于把状态帧和 run.log 的时间戳对上（两者都是同一个 ROS 时钟），
    这样即使规划器重启、rid 归零，也不会把不同会话的日志串在一起。
    """
    events = []
    for obj in iter_jsonl(path):
        if obj.get("kind") == "session":
            events.append({
                "t": _as_float(obj.get("t_wall")),
                "t_ros": _as_float(obj.get("t_ros"), float("nan")),
                "session": True,
                "data": obj,
            })
            continue
        data = _payload(obj, "status")
        if data is None:
            continue
        events.append({
            "t": _as_float(obj.get("t_wall", obj.get("t", 0.0))),
            "t_ros": _as_float(obj.get("t_ros"), float("nan")),
            "session": False,
            "data": data,
        })
    events.sort(key=lambda item: item["t"])
    return events


def counters(data):
    return {key: _as_int(data.get(key, 0)) for key in COUNTER_KEYS}


def load_scene_map(path):
    """可选 scenes.csv：task_id,scene,terrain（scene/terrain 可留空）。"""
    mapping = {}
    if not path:
        return mapping
    with Path(path).open("r", encoding="utf-8-sig", newline="") as handle:
        for row in csv.DictReader(handle):
            try:
                task_id = int(row.get("task_id", ""))
            except (TypeError, ValueError):
                continue
            mapping[task_id] = {
                "scene": (row.get("scene") or "").strip(),
                "terrain": (row.get("terrain") or "").strip(),
            }
    return mapping


# ---------------------------------------------------------------------------
# 按 task_id 切任务
# ---------------------------------------------------------------------------
def build_task_groups(events):
    """按 (session, task_id) 切任务。

    录制端每次启动都写一条 kind=session。会话内计数从 0 重新累计，
    所以遇到 session 标记时清空基线，避免上一会话的 reached/fail 被算进来；
    这样同一个 JSONL 里可以安全地累积多次录制。
    """
    groups = []
    current = None
    previous = None
    session = 0
    session_start = 0.0
    saw_session = False

    def close_current():
        nonlocal current
        if current is not None:
            groups.append(current)
            current = None

    for event in events:
        if event.get("session"):
            close_current()
            previous = None
            saw_session = True
            session += 1
            session_start = event["t"]
            continue

        data = event["data"]
        task_id = _as_int(data.get("task_id", 0))
        if task_id <= 0:
            previous = counters(data)
            continue

        if current is None or task_id != current["task_id"]:
            close_current()
            snapshot = counters(data)
            # 没有 session 标记的旧文件：仍用“累计值是否非零”判断是否中途加入。
            joined_mid = (not saw_session and previous is None and any(
                snapshot[key] > 0
                for key in ("reached_events", "fail_events", "degrade", "backup")))
            baseline = dict(previous) if previous is not None else snapshot
            current = {
                "task_id": task_id,
                "session": session,
                "frames": [],
                "baseline": baseline,
                "joined_mid": joined_mid,
                "session_start_t": session_start,
            }
        current["frames"].append(event)
        previous = counters(data)

    close_current()
    return groups


# ---------------------------------------------------------------------------
# 日志侧辅助（复用 log_query 的解析，避免两套正则漂移）
# ---------------------------------------------------------------------------
def load_log_records(path):
    if not path:
        return []
    sys.path.insert(0, str(TOOL_DIR))
    import log_query  # noqa: E402  （延迟导入：report/selftest 不依赖 ROS）

    return log_query.load([str(path)])


def _record_rid(record):
    value = record.get("fields", {}).get("rid")
    return _as_int(value, -1)


def _rid_range(frames):
    rids = [_as_int(frame["data"].get("rid"), -1) for frame in frames]
    rids = [rid for rid in rids if rid > 0]
    if not rids:
        return None
    return min(rids), max(rids)


# ---------------------------------------------------------------------------
# 单任务判分
# ---------------------------------------------------------------------------
def finalize_task(group, run_t0, log_records, diag_frames, scene_map,
                  default_scene, default_terrain):
    frames = group["frames"]
    base = group["baseline"]
    last = frames[-1]["data"]
    first = frames[0]["data"]
    task_id = group["task_id"]

    # 本任务在 ROS 时钟上的时间窗：优先用它关联日志。
    # 规划器重启后 rid 会从 1 重新开始，只按 rid 关联会把不同会话串在一起。
    ros_times = [frame["t_ros"] for frame in frames
                 if isinstance(frame.get("t_ros"), float) and math.isfinite(frame["t_ros"])]
    ros_lo = min(ros_times) if ros_times else None
    ros_hi = max(ros_times) if ros_times else None

    def log_in_window(record):
        """True/False；返回 None 表示这条状态帧没有 t_ros，调用方退回 rid 判断。"""
        if ros_lo is None or ros_hi is None:
            return None
        stamp = record.get("t")
        return stamp is not None and ros_lo - 0.5 <= stamp <= ros_hi + 1.0

    reached = _as_int(last.get("reached_events")) - base["reached_events"]
    failed = _as_int(last.get("fail_events")) - base["fail_events"]
    degrade = _as_int(last.get("degrade")) - base["degrade"]
    backup = _as_int(last.get("backup")) - base["backup"]

    has_error = any(frame["data"].get("state") == "error" or frame["data"].get("latched") is True
                    for frame in frames)
    terminal = next((frame for frame in frames
                     if frame["data"].get("state") in TERMINAL_STATES), None)
    end_frame = terminal or frames[-1]

    if has_error:
        result = "error"
    elif reached >= 1:
        result = "success"
    elif failed >= 1:
        result = "failed"
    else:
        result = "interrupted"

    rid_range = _rid_range(frames)
    truncated = False
    for record in log_records:
        if record.get("event") != "goal_truncated":
            continue
        in_window = log_in_window(record)
        if in_window is None:
            rid = _record_rid(record)
            in_window = bool(rid_range and rid_range[0] <= rid <= rid_range[1])
        if in_window:
            truncated = True
            break

    success_class = ""
    if result == "success":
        if truncated:
            success_class = "truncated"
        elif degrade > 0:
            success_class = "degraded"
        else:
            success_class = "pure"

    reason = ""
    if result in ("failed", "error"):
        # failed / goal_reached 是单发帧；粘性字段会跟随后续心跳。
        # 这里从后往前找第一个非空值，兼容"单发帧被录漏"和"后续 idle 帧"。
        for frame in reversed(frames):
            value = str(frame["data"].get("last_fail_reason") or "").strip()
            if value:
                reason = value
                break
        if not reason:
            for frame in reversed(frames):
                value = str(frame["data"].get("last_reason") or "").strip()
                if value:
                    reason = value
                    break
        if not reason:
            for frame in reversed(frames):
                msgs = frame["data"].get("msgs") or []
                if isinstance(msgs, list) and msgs:
                    reason = ",".join(str(item) for item in msgs if item)
                    break
    elif result == "interrupted":
        reason = str(last.get("last_reason") or "").strip()

    # 轨迹耗时：优先 debug 日志的精确值（按时间窗关联），其次状态帧里的 plan_ms_last。
    task_plan_ms = []
    for record in log_records:
        if record.get("event") != "total":
            continue
        in_window = log_in_window(record)
        if in_window is None:
            rid = _record_rid(record)
            in_window = bool(rid_range and rid_range[0] <= rid <= rid_range[1])
        if not in_window:
            continue
        fields = record.get("fields", {})
        parts = [_as_float(fields.get(key), 0.0) for key in ("t_init", "t_opt", "t_refine")]
        total = sum(parts) if any(parts) else _as_float(fields.get("total"), 0.0)
        if total > 0.0:
            task_plan_ms.append(total * 1000.0)
    if not task_plan_ms:
        task_plan_ms = [_as_float(frame["data"].get("plan_ms_last"), 0.0) for frame in frames]
        task_plan_ms = [value for value in task_plan_ms if value > 0.0]

    replan_fail_peak = max((_as_int(frame["data"].get("replan_fail")) for frame in frames),
                           default=0)

    # 诊断话题里的 replans 是累计值：用任务窗口首尾做差。
    window = [frame for frame in diag_frames
              if frames[0]["t"] <= frame["t"] <= end_frame["t"]]
    replans = ""
    if window:
        session_start = group.get("session_start_t", 0.0)
        before = [frame for frame in diag_frames
                  if session_start <= frame["t"] < frames[0]["t"]]
        base_frame = before[-1] if before else window[0]
        replans = max(0, _as_int(window[-1]["data"].get("replans"))
                      - _as_int(base_frame["data"].get("replans")))
    elif rid_range:
        replans = rid_range[1] - rid_range[0] + 1

    labels = scene_map.get(task_id, {})
    scene = labels.get("scene") or default_scene or "all"
    terrain = labels.get("terrain") or default_terrain or ""

    return {
        "task_id": task_id,
        "session": group.get("session", 0),
        "scene": scene,
        "terrain": terrain,
        "result": result,
        "success_class": success_class,
        "reason": reason,
        "partial": int(group["joined_mid"]),
        "start_s": round(frames[0]["t"] - run_t0, 2),
        "duration_s": round(end_frame["t"] - frames[0]["t"], 2),
        "replans": replans,
        "replan_fail_peak": replan_fail_peak,
        "backup": backup,
        "degrade": degrade,
        "plan_ms_max": round(max(task_plan_ms), 1) if task_plan_ms else "",
        "frames": len(frames),
        "rid_min": rid_range[0] if rid_range else "",
        "rid_max": rid_range[1] if rid_range else "",
        "first_state": str(first.get("state") or ""),
    }


# ---------------------------------------------------------------------------
# 汇总
# ---------------------------------------------------------------------------
def _median(values):
    values = [value for value in values if value != "" and value is not None]
    if not values:
        return ""
    values = sorted(values)
    mid = len(values) // 2
    if len(values) % 2:
        return values[mid]
    return (values[mid - 1] + values[mid]) / 2.0


def _p90(values):
    values = sorted(value for value in values if value != "" and value is not None)
    if not values:
        return ""
    index = min(len(values) - 1, int(round((len(values) - 1) * 0.9)))
    return values[index]


def _pct(part, total):
    return f"{part / total * 100:.1f}%" if total else "-"


def _fmt(value):
    if value == "" or value is None:
        return "-"
    if isinstance(value, float):
        return f"{value:.1f}"
    return str(value)


def _stats_block(rows, field):
    values = [row.get(field, "") for row in rows]
    return _median(values), _p90(values), max((value for value in values
                                               if value != "" and value is not None), default="")


def build_summary(tasks, log_records, label, log_path, status_path, diag_path):
    total = len(tasks)
    success = sum(task["result"] == "success" for task in tasks)
    pure = sum(task["success_class"] == "pure" for task in tasks)
    degraded = sum(task["success_class"] == "degraded" for task in tasks)
    truncated = sum(task["success_class"] == "truncated" for task in tasks)
    failed = sum(task["result"] == "failed" for task in tasks)
    error = sum(task["result"] == "error" for task in tasks)
    interrupted = sum(task["result"] == "interrupted" for task in tasks)
    partial = sum(task["partial"] for task in tasks)

    lines = [f"# 稳定性报告：{label or 'run'}", ""]
    lines.append(f"- 日志：`{log_path}`" if log_path else "- 日志：（未提供）")
    lines.append(f"- 状态：`{status_path}`")
    lines.append(f"- 诊断：`{diag_path}`" if diag_path else "- 诊断：（未提供）")
    lines.append("")
    lines.append("## 总体")
    lines.append("")
    lines.append("| 指标 | 值 |")
    lines.append("|---|---|")
    lines.append(f"| 任务数 | {total} |")
    lines.append(f"| 成功率 | {success}/{total} = {_pct(success, total)} |")
    lines.append(f"| 严格成功率（pure） | {pure}/{total} = {_pct(pure, total)} |")
    lines.append(f"| 降级成功 | {degraded} |")
    lines.append(f"| 截断成功 | {truncated} |")
    lines.append(f"| 失败 | {failed} |")
    lines.append(f"| 进程内终态 error | {error} |")
    lines.append(f"| 中断（未终结） | {interrupted} |")
    lines.append(f"| 录制从任务中途开始 | {partial} |")
    lines.append("")
    if not log_records:
        lines.append("> 未提供 run.log：`truncated` 无法识别（只能识别 degraded），"
                     "严格成功率可能偏高。")
        lines.append("")

    lines.append("## 按场景")
    lines.append("")
    lines.append("| scene | terrain | 任务 | 成功 | 严格 | 失败 | 中断 | 成功率 | 严格率 |")
    lines.append("|---|---|---|---|---|---|---|---|---|")
    groups = {}
    for task in tasks:
        groups.setdefault((task["scene"], task["terrain"]), []).append(task)
    for (scene, terrain), rows in sorted(groups.items()):
        group_total = len(rows)
        group_success = sum(row["result"] == "success" for row in rows)
        group_pure = sum(row["success_class"] == "pure" for row in rows)
        group_failed = sum(row["result"] == "failed" for row in rows)
        group_interrupted = sum(row["result"] == "interrupted" for row in rows)
        lines.append(
            f"| {scene or '-'} | {terrain or '-'} | {group_total} | {group_success} | "
            f"{group_pure} | {group_failed} | {group_interrupted} | "
            f"{_pct(group_success, group_total)} | {_pct(group_pure, group_total)} |")
    lines.append("")

    session_ids = sorted({int(task.get("session", 0)) for task in tasks})
    if len(session_ids) > 1:
        lines.append("## 按会话")
        lines.append("")
        lines.append("| 会话 | 任务 | 成功 | 严格 | 失败 | 中断 | 成功率 |")
        lines.append("|---|---|---|---|---|---|---|")
        for session_id in session_ids:
            rows = [task for task in tasks if int(task.get("session", 0)) == session_id]
            session_total = len(rows)
            session_success = sum(row["result"] == "success" for row in rows)
            session_pure = sum(row["success_class"] == "pure" for row in rows)
            session_failed = sum(row["result"] == "failed" for row in rows)
            session_interrupted = sum(row["result"] == "interrupted" for row in rows)
            lines.append(
                f"| {session_id} | {session_total} | {session_success} | {session_pure} | "
                f"{session_failed} | {session_interrupted} | "
                f"{_pct(session_success, session_total)} |")
        lines.append("")

    reasons = Counter(task["reason"] or "(unknown)" for task in tasks
                      if task["result"] in ("failed", "error"))
    lines.append("## 失败原因")
    lines.append("")
    if reasons:
        lines.append("| reason | 次数 |")
        lines.append("|---|---|")
        for reason, count in reasons.most_common():
            lines.append(f"| {reason} | {count} |")
    else:
        lines.append("（无失败任务）")
    lines.append("")

    lines.append("## 过程指标（每任务）")
    lines.append("")
    lines.append("| 指标 | 中位 | p90 | 最大 |")
    lines.append("|---|---|---|---|")
    for field, title in (("replans", "规划次数"), ("replan_fail_peak", "replan_fail 峰值"),
                         ("backup", "后撤次数"), ("degrade", "降级次数"),
                         ("plan_ms_max", "单次规划耗时(ms)")):
        median, p90, maximum = _stats_block(tasks, field)
        lines.append(f"| {title} | {_fmt(median)} | {_fmt(p90)} | {_fmt(maximum)} |")
    lines.append("")

    if log_records:
        events = Counter(record.get("event") for record in log_records if record.get("event"))
        lines.append("## 日志侧运行汇总")
        lines.append("")
        lines.append("| event | 次数 |")
        lines.append("|---|---|")
        for name in RUN_EVENT_NAMES:
            if events.get(name):
                lines.append(f"| {name} | {events[name]} |")
        fail_reasons = Counter(record.get("fields", {}).get("reason", "?")
                               for record in log_records
                               if record.get("event") == "replan_failed")
        if fail_reasons:
            lines.append("")
            lines.append("replan_failed 原因分布：" + "、".join(
                f"{reason}×{count}" for reason, count in fail_reasons.most_common(8)))
        health = [record for record in log_records if record.get("event") == "health"]
        if health:
            lines.append("")
            lines.append(f"最近一条 health：`{health[-1]['msg']}`")
        lines.append("")

    return "\n".join(lines) + "\n"


def build_report(log_path, status_path, diag_path, scene="", terrain="", scenes_csv=None,
                 label="", out_dir=None):
    events = load_stream(status_path)
    status_frames = [event for event in events if not event["session"]]
    if not status_frames:
        raise SystemExit(f"状态文件里没有可用帧：{status_path}")
    diag_frames = load_frames(diag_path, "diagnostics") if diag_path else []
    log_records = load_log_records(log_path) if log_path else []
    scene_map = load_scene_map(scenes_csv)

    run_t0 = status_frames[0]["t"]
    tasks = [
        finalize_task(group, run_t0, log_records, diag_frames, scene_map, scene, terrain)
        for group in build_task_groups(events)
    ]
    summary = build_summary(tasks, log_records, label, log_path, status_path, diag_path)
    return {"tasks": tasks, "summary": summary}


def build_log_only_report(log_path, label=""):
    """没有 status.jsonl 时退化成日志汇总（不冒充成功率）。"""
    records = load_log_records(log_path)
    events = Counter(record.get("event") for record in records if record.get("event"))
    fail_reasons = Counter(record.get("fields", {}).get("reason", "?")
                           for record in records if record.get("event") == "replan_failed")
    lines = [f"# 稳定性报告（仅日志）：{label or 'run'}", "",
             f"- 日志：`{log_path}`", "",
             "> 没有 `status.jsonl`，无法按 task_id 判分；以下是运行级日志汇总。", "",
             "| event | 次数 |", "|---|---|"]
    for name, count in events.most_common(20):
        lines.append(f"| {name} | {count} |")
    if fail_reasons:
        lines += ["", "replan_failed 原因分布：" + "、".join(
            f"{reason}×{count}" for reason, count in fail_reasons.most_common(8))]
    return "\n".join(lines) + "\n", {
        "mission_done": events.get("mission_done", 0),
        "mission_failed": events.get("mission_failed", 0),
    }


# ---------------------------------------------------------------------------
# record
# ---------------------------------------------------------------------------
def cmd_record(args):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
    except ImportError:
        print("record 需要 ROS 2 环境（rclpy）；请先 source /opt/ros/humble/setup.bash",
              file=sys.stderr)
        return 2

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    diag_path = Path(args.diag_out) if args.diag_out else out_path.with_name("diagnostics.jsonl")
    diag_path.parent.mkdir(parents=True, exist_ok=True)
    # 默认追加：重复录制不会覆盖上一次的数据；--truncate 才清空重来。
    mode = "w" if args.truncate else "a"

    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class Recorder(Node):
        def __init__(self, status_handle, diag_handle):
            super().__init__("stability_probe_recorder")
            self._status_handle = status_handle
            self._diag_handle = diag_handle
            self.status_count = 0
            self.diag_count = 0
            self.create_subscription(String, args.status_topic, self._on_status, qos)
            self.create_subscription(String, args.diag_topic, self._on_diag, qos)

        def _write(self, handle, kind, message):
            try:
                data = json.loads(message.data)
            except json.JSONDecodeError:
                data = None
            record = {
                "kind": kind,
                "t_wall": time.time(),
                "t_ros": self.get_clock().now().nanoseconds / 1e9,
                "data": data,
            }
            if data is None:
                record["raw"] = message.data
            handle.write(json.dumps(record, ensure_ascii=False) + "\n")
            handle.flush()

        def _on_status(self, message):
            self._write(self._status_handle, "status", message)
            self.status_count += 1

        def _on_diag(self, message):
            self._write(self._diag_handle, "diagnostics", message)
            self.diag_count += 1

    try:
        rclpy.init()
    except Exception as error:  # 环境问题要给人话，而不是 traceback
        print(f"record 初始化 ROS 失败：{error}", file=sys.stderr)
        print("提示：确认已 source ROS 2 环境；若 ~/.ros 不可写，"
              "可把 ROS_LOG_DIR 指到可写目录。", file=sys.stderr)
        return 2

    recorder = None
    status_handle = None
    diag_handle = None
    try:
        status_handle = out_path.open(mode, encoding="utf-8")
        diag_handle = diag_path.open(mode, encoding="utf-8")
        recorder = Recorder(status_handle, diag_handle)
        status_handle.write(json.dumps({
            "kind": "meta",
            "t_wall": time.time(),
            "t_ros": recorder.get_clock().now().nanoseconds / 1e9,
            "host": socket.gethostname(),
            "status_topic": args.status_topic,
            "diag_topic": args.diag_topic,
            "version": 1,
        }, ensure_ascii=False) + "\n")
        # 会话标记：报告据此重置 task_id / 累计计数；同一文件可安全累积多次录制。
        status_handle.write(json.dumps({
            "kind": "session",
            "t_wall": time.time(),
            "t_ros": recorder.get_clock().now().nanoseconds / 1e9,
            "host": socket.gethostname(),
            "version": 1,
        }, ensure_ascii=False) + "\n")
        status_handle.flush()
        print(f"[probe] 只读记录中（{'覆盖' if args.truncate else '追加'}）："
              f"{args.status_topic} -> {out_path}")
        print(f"[probe] 只读记录中：{args.diag_topic} -> {diag_path}")
        print("[probe] 本工具不发布任何话题；目标/START/复位请用遥控器或 RViz。Ctrl-C 停止。")
        started = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(recorder, timeout_sec=0.1)
            if args.duration > 0 and time.monotonic() - started >= args.duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if recorder is not None:
            print(f"[probe] 已记录 status={recorder.status_count} 帧，"
                  f"diagnostics={recorder.diag_count} 帧")
            try:
                recorder.destroy_node()
            except Exception:
                pass
        for handle in (status_handle, diag_handle):
            if handle is not None:
                handle.close()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass
    return 0


# ---------------------------------------------------------------------------
# report
# ---------------------------------------------------------------------------
def cmd_report(args):
    log_path = Path(args.log) if args.log else None
    status_path = Path(args.status) if args.status else None
    diag_path = Path(args.diag) if args.diag else None

    # 显式给出的路径必须存在：拼错时宁可报错，也不要静默退化成别的模式。
    for title, path in (("日志", log_path), ("状态", status_path), ("诊断", diag_path)):
        if path is not None and not path.is_file():
            print(f"[report] {title}不存在：{path}", file=sys.stderr)
            return 2
    if args.scenes and not Path(args.scenes).is_file():
        print(f"[report] scenes.csv 不存在：{args.scenes}", file=sys.stderr)
        return 2
    if status_path is None and log_path is None:
        print("report 至少需要 --status 或 --log", file=sys.stderr)
        return 2

    # 只给 --log 时，按同目录自动找 status/diagnostics（record 的默认布局）。
    if status_path is None:
        candidate = log_path.parent / "status.jsonl"
        status_path = candidate if candidate.is_file() else None
    if diag_path is None and log_path is not None:
        candidate = log_path.parent / "diagnostics.jsonl"
        diag_path = candidate if candidate.is_file() else None

    # 录制了但规划器没起/没收到消息：status 里只有 meta，退化成日志汇总。
    if status_path is not None and not any(
            not event["session"] for event in load_stream(status_path)):
        status_path = None
        if log_path is None:
            print("[report] 没有可判分的数据：status 为空且未提供 run.log",
                  file=sys.stderr)
            return 2
        print("[report] 状态文件没有可用帧（规划器可能没启动）；改用日志汇总",
              file=sys.stderr)

    base_dir = status_path.parent if status_path else log_path.parent
    out_dir = Path(args.out) if args.out else base_dir / "stability_report"
    out_dir.mkdir(parents=True, exist_ok=True)

    if status_path is None:
        summary, _ = build_log_only_report(log_path, args.label)
        (out_dir / "summary.md").write_text(summary, encoding="utf-8")
        print(summary)
        print(f"[report] 已写入 {out_dir / 'summary.md'}")
        return 0

    report = build_report(log_path, status_path, diag_path, args.scene, args.terrain,
                          args.scenes, args.label, out_dir)
    tasks = report["tasks"]

    csv_path = out_dir / "per_task.csv"
    fields = ["session", "task_id", "scene", "terrain", "result", "success_class", "reason",
              "partial", "start_s", "duration_s", "replans", "replan_fail_peak",
              "backup", "degrade", "plan_ms_max", "frames", "rid_min", "rid_max",
              "first_state"]
    with csv_path.open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(tasks)

    summary_path = out_dir / "summary.md"
    summary_path.write_text(report["summary"], encoding="utf-8")
    print(report["summary"])
    print(f"[report] 任务明细：{csv_path}")
    print(f"[report] 汇总报告：{summary_path}")
    return 0


# ---------------------------------------------------------------------------
# run（一键：录制 -> 停止 -> 判分）
# ---------------------------------------------------------------------------
def cmd_run(args):
    run_dir = Path(args.dir) if args.dir else Path("runs") / time.strftime("%Y%m%d-%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)

    status_path = Path(args.status) if args.status else run_dir / "status.jsonl"
    diag_path = Path(args.diag) if args.diag else run_dir / "diagnostics.jsonl"
    log_path = Path(args.log) if args.log else run_dir / "run.log"
    report_dir = Path(args.report_out) if args.report_out else run_dir / "stability_report"

    print(f"[run] 运行目录：{run_dir}")
    if log_path.is_file():
        print(f"[run] 日志：{log_path}")
    else:
        print(f"[run] 警告：{log_path} 还不存在；判分将只基于 status"
              "（truncated 无法识别）")
        print(f"[run] 提示：ros2 launch ... 2>&1 | tee {log_path}")
    if status_path.exists() and not args.truncate:
        print(f"[run] 追加模式：已有记录会保留（{status_path}）；"
              "要清空重来用 --truncate")
    print("[run] Ctrl-C 结束录制后会自动判分")

    # 复用 record / report，保证“分步”和“一键”走的是同一套逻辑。
    record_args = argparse.Namespace(
        out=str(status_path),
        diag_out=str(diag_path),
        duration=args.duration,
        truncate=args.truncate,
        status_topic=args.status_topic,
        diag_topic=args.diag_topic,
    )
    result = cmd_record(record_args)
    if result != 0:
        return result

    print("[run] 录制结束，开始判分……")
    report_args = argparse.Namespace(
        log=str(log_path) if log_path.is_file() else "",
        status=str(status_path),
        diag=str(diag_path) if diag_path.is_file() else "",
        scene=args.scene,
        terrain=args.terrain,
        scenes=args.scenes,
        label=args.label or run_dir.name,
        out=str(report_dir),
    )
    return cmd_report(report_args)


# ---------------------------------------------------------------------------
# selftest（合成数据，不依赖 ROS）
# ---------------------------------------------------------------------------
def _status_line(t, **kwargs):
    data = {
        "state": "running", "task_id": 0, "have_goal": False,
        "reached_events": 0, "fail_events": 0, "degrade": 0, "backup": 0,
        "replan_fail": 0, "rid": 0, "latched": False,
    }
    data.update(kwargs)
    return json.dumps({"kind": "status", "t_wall": t, "t_ros": t, "data": data},
                      ensure_ascii=False)


def _session_line(t):
    return json.dumps({"kind": "session", "t_wall": t, "t_ros": t},
                      ensure_ascii=False)


def _diag_line(t, replans, plan_ms=0.0):
    return json.dumps({"kind": "diagnostics", "t_wall": t,
                       "data": {"replans": replans, "replan_ok": replans,
                                "plan_ms_last": plan_ms, "plan_ms_max": plan_ms}},
                      ensure_ascii=False)


def _log_line(t, level, message):
    return f"[scan_planner_node-1] [{level}] [{t:.3f}] [scan_planner_node]: {message}"


def cmd_selftest(_args):
    with tempfile.TemporaryDirectory() as temp_dir:
        root = Path(temp_dir)
        status_path = root / "status.jsonl"
        diag_path = root / "diagnostics.jsonl"
        log_path = root / "run.log"
        scenes_path = root / "scenes.csv"

        lines = [
            _status_line(1000.0, state="idle", task_id=0, have_goal=False),
            # task 1：纯成功
            _status_line(1000.5, task_id=1, have_goal=True, rid=1),
            _status_line(1001.0, task_id=1, have_goal=True, rid=3),
            _status_line(1001.5, state="goal_reached", task_id=1, have_goal=True,
                         reached_events=1, rid=4),
            _status_line(1002.0, state="idle", task_id=1, have_goal=False, reached_events=1),
            # task 2：降级成功
            _status_line(1002.5, task_id=2, have_goal=True, reached_events=1, rid=5),
            _status_line(1003.5, state="goal_reached", task_id=2, have_goal=True,
                         reached_events=2, degrade=1, rid=7),
            _status_line(1004.0, state="idle", task_id=2, have_goal=False,
                         reached_events=2, degrade=1),
            # task 3：失败
            _status_line(1004.5, task_id=3, have_goal=True, reached_events=2, degrade=1, rid=8),
            _status_line(1005.5, state="failed", task_id=3, have_goal=False,
                         fail_events=1, degrade=1, replan_fail=4, rid=10,
                         last_fail_reason="optimize_failed", last_reason="optimize_failed"),
            _status_line(1006.0, state="idle", task_id=3, fail_events=1, degrade=1),
            # task 4：录制结束时仍未终结
            _status_line(1006.5, task_id=4, have_goal=True, fail_events=1, degrade=1, rid=11),
            _status_line(1007.0, task_id=4, have_goal=True, fail_events=1, degrade=1, rid=11),
            # task 5：截断成功
            _status_line(1007.5, task_id=5, have_goal=True, fail_events=1, degrade=1, rid=12),
            _status_line(1008.5, state="goal_reached", task_id=5, have_goal=True,
                         reached_events=3, fail_events=1, degrade=1, rid=13),
            _status_line(1009.0, state="idle", task_id=5, reached_events=3, fail_events=1,
                         degrade=1),
        ]
        status_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        diag_path.write_text("\n".join([
            _diag_line(1000.0, 0),
            _diag_line(1001.0, 2, 12.0),
            _diag_line(1002.0, 4, 15.0),
            _diag_line(1004.0, 7, 11.0),
            _diag_line(1006.0, 10, 9.0),
            _diag_line(1009.0, 13, 14.0),
        ]) + "\n", encoding="utf-8")
        log_path.write_text("\n".join([
            _log_line(1001.5, "INFO", "[fsm] event=mission_done reason=GOAL_REACHED rid=4"),
            _log_line(1003.5, "INFO", "[fsm] event=mission_done reason=GOAL_REACHED rid=7"),
            _log_line(1005.5, "WARN", "[fsm] event=mission_failed reason=CONSECUTIVE_FAIL_LIMIT "
                                      "detail=optimize_failed rid=10"),
            _log_line(1008.0, "WARN", "[fsm] event=goal_truncated rid=12 from=(1.0,2.0,0.3) "
                                      "to=(0.5,1.5,0.3)"),
            _log_line(1008.5, "INFO", "[fsm] event=mission_done reason=GOAL_REACHED rid=13"),
            _log_line(1004.0, "WARN", "[fsm] event=replan_failed rid=9 traj_id=3 "
                                      "reason=astar_no_path replan_fail=2/20"),
        ]) + "\n", encoding="utf-8")
        scenes_path.write_text(
            "task_id,scene,terrain\n1,corridor,flat\n2,corridor,flat\n3,corridor,flat\n"
            "4,stairs,stair\n5,stairs,stair\n", encoding="utf-8")

        report = build_report(log_path, status_path, diag_path, scenes_csv=scenes_path,
                              label="selftest")
        tasks = {task["task_id"]: task for task in report["tasks"]}

        assert len(tasks) == 5, tasks
        assert tasks[1]["result"] == "success" and tasks[1]["success_class"] == "pure", tasks[1]
        assert tasks[2]["result"] == "success" and tasks[2]["success_class"] == "degraded", tasks[2]
        assert tasks[3]["result"] == "failed" and tasks[3]["reason"] == "optimize_failed", tasks[3]
        assert tasks[3]["replan_fail_peak"] == 4, tasks[3]
        assert tasks[4]["result"] == "interrupted", tasks[4]
        assert tasks[5]["result"] == "success" and tasks[5]["success_class"] == "truncated", tasks[5]

        success = sum(task["result"] == "success" for task in tasks.values())
        pure = sum(task["success_class"] == "pure" for task in tasks.values())
        assert (success, pure) == (3, 1), (success, pure)
        assert "60.0%" in report["summary"], report["summary"]
        assert "corridor" in report["summary"] and "stairs" in report["summary"]

        # 无诊断文件时也要能跑（replans 退化成 rid 跨度）
        fallback = build_report(log_path, status_path, None, scenes_csv=scenes_path)
        assert len(fallback["tasks"]) == 5

        # 录制从任务中途开始：首个任务帧的累计值已非零 → partial=1
        mid_path = root / "status_mid.jsonl"
        mid_path.write_text("\n".join([
            _status_line(2000.0, task_id=7, have_goal=True, reached_events=2,
                         fail_events=1, rid=21),
            _status_line(2001.0, state="goal_reached", task_id=7, have_goal=True,
                         reached_events=3, fail_events=1, rid=22),
        ]) + "\n", encoding="utf-8")
        mid = build_report(None, mid_path, None)
        assert mid["tasks"][0]["partial"] == 1, mid["tasks"]
        assert mid["tasks"][0]["result"] == "success", mid["tasks"]

        # 同一文件累积两次录制（规划器重启、task_id 从 1 重新开始）：
        # 必须按 session 分开，不能把两次的 task 1 合并成一个。
        multi_path = root / "status_multi.jsonl"
        multi_path.write_text("\n".join([
            _session_line(3000.0),
            _status_line(3000.5, task_id=1, have_goal=True, rid=1),
            _status_line(3001.5, state="goal_reached", task_id=1, have_goal=True,
                         reached_events=1, rid=2),
            _session_line(3010.0),
            _status_line(3010.5, task_id=1, have_goal=True, rid=1),
            _status_line(3011.5, state="failed", task_id=1, fail_events=1, rid=2,
                         last_fail_reason="optimize_failed"),
        ]) + "\n", encoding="utf-8")
        multi = build_report(None, multi_path, None)
        assert len(multi["tasks"]) == 2, multi["tasks"]
        assert multi["tasks"][0]["session"] != multi["tasks"][1]["session"], multi["tasks"]
        assert multi["tasks"][0]["result"] == "success", multi["tasks"][0]
        assert multi["tasks"][1]["result"] == "failed", multi["tasks"][1]
        assert "按会话" in multi["summary"], multi["summary"]

        # 两个会话的 rid 都从 1 开始：truncated 只能记到日志时间落点所在的会话。
        window_status = root / "status_window.jsonl"
        window_status.write_text("\n".join([
            _session_line(3000.0),
            _status_line(3000.5, task_id=1, have_goal=True, rid=1),
            _status_line(3001.5, state="goal_reached", task_id=1, have_goal=True,
                         reached_events=1, rid=2),
            _session_line(3010.0),
            _status_line(3010.5, task_id=1, have_goal=True, rid=1),
            _status_line(3011.5, state="goal_reached", task_id=1, have_goal=True,
                         reached_events=1, rid=2),
        ]) + "\n", encoding="utf-8")
        window_log = root / "window.log"
        window_log.write_text(
            _log_line(3010.8, "WARN",
                      "[fsm] event=goal_truncated rid=1 from=(1.0,2.0,0.3) to=(0.5,1.5,0.3)")
            + "\n", encoding="utf-8")
        windowed = build_report(window_log, window_status, None)
        assert windowed["tasks"][0]["success_class"] == "pure", windowed["tasks"][0]
        assert windowed["tasks"][1]["success_class"] == "truncated", windowed["tasks"][1]

    print("[selftest] stability_probe OK（5 个任务：pure/degraded/failed/interrupted/truncated）")
    return 0


# ---------------------------------------------------------------------------
# 入口
# ---------------------------------------------------------------------------
def build_parser():
    parser = argparse.ArgumentParser(
        description="SCAN-Planner 稳定性探针：只读记录 + 离线成功率报告")
    sub = parser.add_subparsers(dest="command", required=True)

    record = sub.add_parser("record", help="只读订阅 status/diagnostics 并写 JSONL")
    record.add_argument("--out", default="stability/status.jsonl",
                        help="status JSONL 输出路径（默认 stability/status.jsonl）")
    record.add_argument("--diag-out", default="",
                        help="diagnostics JSONL 路径（默认与 status 同目录）")
    record.add_argument("--duration", type=float, default=0.0,
                        help="录制时长（秒）；0 表示一直录到 Ctrl-C")
    record.add_argument("--truncate", action="store_true",
                        help="覆盖已有文件（默认追加，不丢历史）")
    record.add_argument("--status-topic", default=STATUS_TOPIC)
    record.add_argument("--diag-topic", default=DIAG_TOPIC)
    record.set_defaults(func=cmd_record)

    run = sub.add_parser("run", help="一键：录制 -> Ctrl-C -> 自动判分")
    run.add_argument("--dir", default="", help="运行目录（默认 runs/<时间戳>）")
    run.add_argument("--log", default="", help="run.log 路径（默认 <dir>/run.log）")
    run.add_argument("--status", default="", help="status JSONL（默认 <dir>/status.jsonl）")
    run.add_argument("--diag", default="",
                     help="diagnostics JSONL（默认 <dir>/diagnostics.jsonl）")
    run.add_argument("--report-out", default="",
                     help="报告目录（默认 <dir>/stability_report）")
    run.add_argument("--duration", type=float, default=0.0,
                     help="录制时长（秒）；0 表示录到 Ctrl-C")
    run.add_argument("--truncate", action="store_true",
                     help="覆盖已有记录（默认追加，不丢历史）")
    run.add_argument("--status-topic", default=STATUS_TOPIC)
    run.add_argument("--diag-topic", default=DIAG_TOPIC)
    run.add_argument("--scene", default="", help="整份录制的场景名（默认 all）")
    run.add_argument("--terrain", default="",
                     choices=["", "flat", "stair", "mixed", "unknown"],
                     help="场景标签，仅用于分组；与限速逻辑无关")
    run.add_argument("--scenes", default="", help="可选 scenes.csv：task_id,scene,terrain")
    run.add_argument("--label", default="", help="报告标题（默认取目录名）")
    run.set_defaults(func=cmd_run)

    report = sub.add_parser("report", help="按 task_id 判分并输出 CSV/Markdown")
    report.add_argument("--log", default="", help="run.log 路径（可选）")
    report.add_argument("--status", default="", help="status JSONL 路径")
    report.add_argument("--diag", default="", help="diagnostics JSONL 路径（可选）")
    report.add_argument("--scene", default="", help="整份录制的场景名（默认 all）")
    report.add_argument("--terrain", default="",
                        choices=["", "flat", "stair", "mixed", "unknown"],
                        help="场景标签，仅用于分组；与限速逻辑无关")
    report.add_argument("--scenes", default="", help="可选 scenes.csv：task_id,scene,terrain")
    report.add_argument("--label", default="", help="报告标题")
    report.add_argument("--out", default="", help="输出目录（默认 <status 同目录>/stability_report）")
    report.set_defaults(func=cmd_report)

    selftest = sub.add_parser("selftest", help="用合成数据自测判分逻辑（不接触真机）")
    selftest.set_defaults(func=cmd_selftest)
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
