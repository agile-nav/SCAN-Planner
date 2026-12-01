#!/usr/bin/env bash
# 一键运行任务状态机校验：自动 source ROS 环境后执行 mission_status_check.py。
# 用法：./tools/run_mission_status_check.sh [--check reach|pause_resume|failed] [其他参数]
set -euo pipefail
_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=tools/ros_env.sh
. "$_dir/ros_env.sh"
exec "$_dir/mission_status_check.py" "$@"
