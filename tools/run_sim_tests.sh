#!/usr/bin/env bash
# ============================================================================
# run_sim_tests.sh —— 仿真测试分层入口
#
# 模式：
#   safety       所有场景都必须通过的安全不变量
#   global_path  全局路径策略
#   terrain      地形速度模式
#   z            z 场景 / 3D A*
#   all          全部规划器测试
#
# 只跑仿真/单元/启动测试，不控制真机。
# ============================================================================
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-safety}"
WS="${SCAN_WS:-$ROOT}"
PKGS=(plan_env path_searching bspline_opt traj_utils scan_planner)

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[error] 找不到 /opt/ros/humble/setup.bash" >&2
  exit 2
fi
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo "[error] 找不到 $WS/install/setup.bash，请先 colcon build" >&2
  exit 2
fi

unset LD_LIBRARY_PATH || true
# ROS setup scripts reference unset vars; temporarily disable nounset.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

export ROS_LOG_DIR="${ROS_LOG_DIR:-$WS/log/sim_tests}"
export ROS_HOME="${ROS_HOME:-$WS/.ros_sim_tests}"
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"

run_tests() {
  local title="$1"; shift
  local regex="$1"; shift
  echo "============================================================"
  echo " $title"
  echo "============================================================"
  colcon test --packages-select "${PKGS[@]}" \
    --ctest-args -R "$regex" \
    --event-handlers console_direct+ \
    --return-code-on-test-failure
  colcon test-result --verbose
}

case "$MODE" in
  safety)
    run_tests "安全不变量" \
      'test_test_dynamic_reference_tf_launch|test_test_dynamic_reference_tf_jump|test_test_emergency_stop_timeout|test_test_controller_disabled_stop|test_astar_node_state'
    ;;
  global_path)
    run_tests "全局路径策略" \
      'test_test_degrade_external_launch|test_fsm_config|test_guide_sampling_utils'
    ;;
  terrain)
    run_tests "地形速度模式" \
      'test_terrain_speed_governor|test_terrain_speed_mode'
    if [[ -x "$ROOT/tools/sim_terrain_speed_check.sh" ]]; then
      "$ROOT/tools/sim_terrain_speed_check.sh"
    fi
    ;;
  z)
    run_tests "z 场景 / 3D A*" \
      'test_astar_node_state|test_sim_z'
    if [[ -x "$ROOT/tools/sim_check.sh" ]]; then
      "$ROOT/tools/sim_check.sh" stairs_up || true
      "$ROOT/tools/sim_check.sh" stairs_down || true
    fi
    ;;
  all)
    echo "============================================================"
    echo " 全部规划器测试"
    echo "============================================================"
    colcon test --packages-select "${PKGS[@]}" \
      --event-handlers console_direct+ \
      --return-code-on-test-failure
    colcon test-result --verbose
    ;;
  -h|--help)
    sed -n '2,20p' "$0"
    ;;
  *)
    echo "未知模式: $MODE" >&2
    sed -n '2,20p' "$0" >&2
    exit 2
    ;;
esac
