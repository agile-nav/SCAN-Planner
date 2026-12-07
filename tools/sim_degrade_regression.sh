#!/usr/bin/env bash
# 六种降级模式回归；在 sim 验证工作树根目录执行。
# 依赖 tools/mock_global_planner.py 和 tools/sim_check.sh。
set -e

ROBOT="${ROBOT:-go2}"
SCENARIO="${SCENARIO:-goal_in_wall}"
for mode in success original_timeout timeout empty wrong_endpoint; do
  echo "=== degrade mode: ${mode} ==="
  (MOCK_MODE="${mode}" ROS_LOG_DIR="${PWD}/log/ros" timeout 90     python3 tools/mock_global_planner.py > "mock_${mode}.log" 2>&1 &)
  sleep 1
  ROS_LOG_DIR="${PWD}/log/ros" timeout 80     tools/sim_check.sh --scenario "${SCENARIO}" --robot "${ROBOT}" > "sim_${mode}.log" 2>&1
  tail -4 "sim_${mode}.log"
  pkill -f "python3 tools/mock_global_planner.py" 2>/dev/null || true
  sleep 1
done

echo "=== degrade mode: no subscriber ==="
ROS_LOG_DIR="${PWD}/log/ros" timeout 80   tools/sim_check.sh --scenario "${SCENARIO}" --robot "${ROBOT}" > sim_no_subscriber.log 2>&1
tail -4 sim_no_subscriber.log
