#!/usr/bin/env bash
# ============================================================================
# tools/sim_terrain_speed_scenario_check.sh
# 仿真功能场景：AUTO 进入/退出楼梯 + 运行中模式 + 任务结束模式保持/复位
#
# 这里用"合成全局路径"作为地形刺激，只验证地形速度功能是否按预期改变
# 模式和 speed_limit；不把"机器人能否真正爬上台阶"作为通过标准。
# ============================================================================
ROBOT="${ROBOT:-a2}"
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "${WS}/install/setup.bash"
export HOME="${HOME:-${WS}/build/sim_home}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${WS}/log/sim_terrain_speed}"
mkdir -p "${ROS_LOG_DIR}"
LOG="${ROS_LOG_DIR}/terrain_scenario_${ROBOT}.log"
LAUNCH_PID=""
trap 'stop_stack' EXIT INT TERM
stop_stack() {
  if [ -n "${LAUNCH_PID}" ]; then
    kill -INT -"${LAUNCH_PID}" 2>/dev/null
    for _ in $(seq 1 20); do kill -0 -"${LAUNCH_PID}" 2>/dev/null || break; sleep 0.5; done
    kill -9 -"${LAUNCH_PID}" 2>/dev/null
    LAUNCH_PID=""
  fi
}
fail() { echo "FAIL: $*" >&2; exit 1; }
pass() { echo "  PASS: $*"; }

wait_speed() {
  local want="$1" timeout_s="${2:-12}" i out val
  for i in $(seq 1 $((timeout_s * 2))); do
    out=$(timeout 2 ros2 topic echo /planning/speed_limit --once 2>/dev/null || true)
    val=$(python3 -c 'import sys,re
s=sys.stdin.read(); m=re.search(r"data:\s*([0-9.]+)",s); print(m.group(1) if m else "nan")' <<<"${out}")
    python3 -c 'import sys; assert abs(float(sys.argv[1])-float(sys.argv[2]))<1e-3' "${val}" "${want}" 2>/dev/null && return 0
    sleep 0.5
  done
  return 1
}

state_json() {
  local out
  out=$(timeout 5 ros2 topic echo /planning/terrain_speed_state --once --full-length 2>/dev/null || true)
  python3 -c 'import sys,json,re
s=sys.stdin.read(); m=re.search(r"\{.*\}", s, re.S)
print(json.dumps(json.loads(m.group(0))) if m else "{}")' <<<"${out}"
}

state_field() {
  local field="$1" state
  state=$(state_json)
  python3 -c 'import sys,json; d=json.loads(sys.argv[1]); v=d.get(sys.argv[2], ""); print(str(v).lower() if isinstance(v,bool) else v)' "${state}" "${field}"
}

wait_state() {
  local field="$1" want="$2" timeout_s="${3:-12}" i val
  for i in $(seq 1 $((timeout_s * 2))); do
    val=$(state_field "${field}")
    [ "${val}" = "${want}" ] && return 0
    sleep 0.5
  done
  return 1
}

assert_speed() {
  local want="$1" out val
  out=$(timeout 5 ros2 topic echo /planning/speed_limit --once 2>/dev/null || true)
  val=$(python3 -c 'import sys,re
s=sys.stdin.read(); m=re.search(r"data:\s*([0-9.]+)",s); print(m.group(1) if m else "nan")' <<<"${out}")
  python3 -c 'import sys; a=float(sys.argv[1]); b=float(sys.argv[2]); assert abs(a-b)<1e-3,(a,b)' "${val}" "${want}" \
    || fail "speed_limit expected ${want}, got ${val}"
  pass "speed_limit=${want}"
}

publish_path() {
  local shape="$1" x0="$2" y0="$3" z0="$4" length="${5:-2.5}"
  timeout 12 python3 "${WS}/tools/terrain_speed_test_path.py" \
    --shape "${shape}" --x0 "${x0}" --y0 "${y0}" --z0 "${z0}" --length "${length}" \
    --duration 1.0 >/dev/null 2>&1 || fail "发布 ${shape} 路径失败"
}

echo "启动仿真场景：${ROBOT}"
setsid ros2 launch scan_planner run_sim.launch.py \
  navi_mode:=3 robot:="${ROBOT}" use_gpu:=false obstacle_number:=0 \
  auto_enable:=true >"${LOG}" 2>&1 &
LAUNCH_PID=$!
for _ in $(seq 1 60); do
  ros2 service list 2>/dev/null | grep -q '^/local_planner/set_terrain_speed_enable$' && break
  sleep 1
done
ros2 service list 2>/dev/null | grep -q '^/local_planner/set_terrain_speed_enable$' \
  || { tail -30 "${LOG}" >&2; fail "仿真栈未就绪"; }
pass "仿真栈就绪"

# AUTO：合成坡道路径触发 STAIR
timeout 5 ros2 topic pub --once /planning/terrain_speed_mode std_msgs/msg/UInt8 "{data: 0}" >/dev/null 2>&1
publish_path slope -5.5 5.5 0.5 3.0
wait_state stair true 15 || fail "AUTO 未进入 STAIR（合成坡道路径）"
assert_speed 0.5
pass "AUTO 坡道 -> STAIR"

# AUTO：切回平路后退出 STAIR
publish_path flat -5.5 5.5 0.5 3.0
wait_speed 1.0 15 || fail "AUTO 未恢复平地速度（合成平路路径）"
pass "AUTO 平路 -> 恢复 1.0"

# 运行中关闭：先让任务进入 EXEC，再切 OFF，验证强制重规划
DONE_BEFORE=$(grep -c 'event=mission_done' "${LOG}" 2>/dev/null || true)
publish_path flat -5.5 5.5 0.5 3.0
sleep 1.0
timeout 5 ros2 service call /local_planner/set_terrain_speed_enable \
  std_srvs/srv/SetBool "{data: false}" >/tmp/terrain_scenario_service.out 2>&1 || true
grep -q 'success=True' /tmp/terrain_scenario_service.out || fail "SetBool(false) 回执失败"
grep -q 'mode=OFF' /tmp/terrain_scenario_service.out || fail "SetBool(false) 未说明 OFF"
wait_state effective_mode OFF 5 || fail "OFF 未生效"
assert_speed 1.0
grep -q 'TERRAIN_SPEED' "${LOG}" || fail "运行中切 OFF 未触发 TERRAIN_SPEED 重规划"
pass "运行中切 OFF 并触发强制重规划"

# 任务结束：默认保持 OFF
for _ in $(seq 1 40); do
  DONE_NOW=$(grep -c 'event=mission_done' "${LOG}" 2>/dev/null || true)
  [ "${DONE_NOW:-0}" -gt "${DONE_BEFORE:-0}" ] && break
  sleep 0.5
done
DONE_NOW=$(grep -c 'event=mission_done' "${LOG}" 2>/dev/null || true)
[ "${DONE_NOW:-0}" -gt "${DONE_BEFORE:-0}" ] || fail "任务未结束，无法验证模式保持"
wait_state effective_mode OFF 5 || fail "任务结束后 OFF 未保持"
pass "任务结束后模式保持 OFF"

# 任务结束复位：reset_on_task_end=true 后回 AUTO
timeout 5 ros2 param set --no-daemon /scan_planner_node fsm.terrain_speed_reset_on_task_end true >/dev/null 2>&1 || fail "设置 reset_on_task_end 失败"
timeout 5 ros2 topic pub --once /planning/terrain_speed_mode std_msgs/msg/UInt8 "{data: 3}" >/dev/null 2>&1
wait_state effective_mode FORCE_STAIR 5 || fail "FORCE_STAIR 未生效"
# 从当前里程计位置向前发一条平路，保证有新的任务目标
ODOM=$(timeout 3 ros2 topic echo /quad_0/body_pose --once 2>/dev/null || true)
X=$(python3 -c 'import sys,re
s=sys.stdin.read(); m=re.search(r"position:\s*\n\s*x:\s*([-0-9.]+)",s); print(m.group(1) if m else "-5.5")' <<<"${ODOM}")
Y=$(python3 -c 'import sys,re
s=sys.stdin.read(); m=re.search(r"position:\s*\n\s*x:\s*[-0-9.]+\s*\n\s*y:\s*([-0-9.]+)",s); print(m.group(1) if m else "5.5")' <<<"${ODOM}")
Z=$(python3 -c 'import sys,re
s=sys.stdin.read(); m=re.search(r"position:\s*\n\s*x:\s*[-0-9.]+\s*\n\s*y:\s*[-0-9.]+\s*\n\s*z:\s*([-0-9.]+)",s); print(m.group(1) if m else "0.5")' <<<"${ODOM}")
DONE_BEFORE=$(grep -c 'event=mission_done' "${LOG}" 2>/dev/null || true)
publish_path flat "${X}" "${Y}" "${Z}" 2.0
for _ in $(seq 1 40); do
  DONE_NOW=$(grep -c 'event=mission_done' "${LOG}" 2>/dev/null || true)
  [ "${DONE_NOW:-0}" -gt "${DONE_BEFORE:-0}" ] && break
  sleep 0.5
done
DONE_NOW=$(grep -c 'event=mission_done' "${LOG}" 2>/dev/null || true)
[ "${DONE_NOW:-0}" -gt "${DONE_BEFORE:-0}" ] || fail "第二个任务未结束"
wait_state effective_mode AUTO 8 || fail "reset_on_task_end=true 后未恢复 AUTO"
pass "reset_on_task_end=true 后恢复 AUTO"

echo "全部地形速度功能场景通过"
