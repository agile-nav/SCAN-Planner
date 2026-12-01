# ============================================================================
# 文件：launch/robot_profile.py —— 真机 launch 共用的机型档案工具
#
# 目的：run.launch.py 不再自己维护“读档案、取节点参数”的逻辑。
# 机型模型/xacro 相关函数已随仿真栈迁移到 sim 分支。
# ============================================================================
"""Shared helpers for loading robot profiles."""

import os

import yaml


def as_bool(value):
    return str(value).lower() in ("1", "true", "yes", "on")


def profile_path(scan_share, robot):
    return os.path.join(scan_share, "config", "robots", robot + ".yaml")


def load_robot_profile(scan_share, robot):
    path = profile_path(scan_share, robot)
    if not os.path.isfile(path):
        profile_dir = os.path.dirname(path)
        available = []
        if os.path.isdir(profile_dir):
            available = sorted(name[:-5] for name in os.listdir(profile_dir)
                               if name.endswith(".yaml"))
        raise RuntimeError(
            "unknown robot profile '%s'; available profiles: %s"
            % (robot, ", ".join(available) if available else "(none)"))
    with open(path, "r", encoding="utf-8") as handle:
        return yaml.safe_load(handle) or {}


def load_profile_file(path):
    if not path or not os.path.isfile(path):
        raise RuntimeError("robot profile file not found: %s" % path)
    with open(path, "r", encoding="utf-8") as handle:
        return yaml.safe_load(handle) or {}


def profile_params(profile, node_name):
    return dict(profile.get(node_name, {}).get("ros__parameters", {}) or {})
