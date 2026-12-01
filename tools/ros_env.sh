#!/usr/bin/env bash
# 被 tools/run_*.sh source：自动加载 ROS 2 与当前工作空间环境。
# 可通过环境变量覆盖：
#   ROS_SETUP   ROS 2 安装的 setup.bash（默认 /opt/ros/humble/setup.bash）
#   SCAN_WS     工作空间根目录（默认按本文件位置向上找仓库根）

_scan_tool_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -z "${ROS_SETUP:-}" ]; then
  ROS_SETUP=/opt/ros/humble/setup.bash
fi
if [ -f "$ROS_SETUP" ]; then
  # shellcheck disable=SC1090
  . "$ROS_SETUP"
else
  echo "警告: 未找到 ROS_SETUP=$ROS_SETUP，跳过 ROS 环境加载" >&2
fi

_scan_ws="${SCAN_WS:-}"
if [ -z "$_scan_ws" ]; then
  _scan_ws="$(git -C "$_scan_tool_dir" rev-parse --show-toplevel 2>/dev/null || true)"
fi
if [ -z "$_scan_ws" ]; then
  _scan_ws="$(cd "$_scan_tool_dir/.." && pwd)"
fi
if [ -f "$_scan_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  . "$_scan_ws/install/setup.bash"
fi

unset _scan_tool_dir _scan_ws
