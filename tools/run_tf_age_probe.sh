#!/usr/bin/env bash
# 一键运行参考 TF 新鲜度探测：自动 source ROS 环境后执行 tf_age_probe.py。
# 用法：./tools/run_tf_age_probe.sh [探测秒数]
set -euo pipefail
_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=tools/ros_env.sh
. "$_dir/ros_env.sh"
exec "$_dir/clock_sync_test/tf_age_probe.py" "$@"
