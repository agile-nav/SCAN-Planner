#!/usr/bin/env bash
# ============================================================================
# tools/sim_terrain_speed_check.sh
# 仿真接口自检：地形速度模式 / 回执 / 动态限值 / 原子参数
#
# 只启动空地图 navi_mode:=1 仿真栈，不发目标、不驱动底盘；所有断言只读
# planning/terrain_speed_state、planning/speed_limit 和 ROS 服务/参数返回。
# ============================================================================
SCENARIO_ROBOT="${ROBOT:-a2}"
# 隔离 DDS 域，避免其他仿真/残留节点影响接口自检。
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "${WS}/install/setup.bash"
export HOME="${HOME:-${WS}/build/sim_home}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${WS}/log/sim_terrain_speed}"
mkdir -p "${ROS_LOG_DIR}"
LOG="${ROS_LOG_DIR}/terrain_speed_${SCENARIO_ROBOT}.log"
LAUNCH_PID=""

stop_stack() {
  if [ -n "${LAUNCH_PID}" ]; then
    kill -INT -"${LAUNCH_PID}" 2>/dev/null
    for _ in $(seq 1 20); do kill -0 -"${LAUNCH_PID}" 2>/dev/null || break; sleep 0.5; done
    kill -9 -"${LAUNCH_PID}" 2>/dev/null
    LAUNCH_PID=""
  fi
}
trap stop_stack EXIT INT TERM

fail() { echo "FAIL: $*" >&2; exit 1; }
pass() { echo "  PASS: $*"; }

wait_ready() {
  for _ in $(seq 1 60); do
    if ros2 service list 2>/dev/null | grep -q '^/local_planner/set_terrain_speed_enable$'; then
      return 0
    fi
    sleep 1
  done
  return 1
}

state_json() {
  local out
  out=$(timeout 5 ros2 topic echo /planning/terrain_speed_state --once --full-length 2>/dev/null || true)
  python3 -c 'import sys,json,re
s=sys.stdin.read(); m=re.search(r"\{.*\}", s, re.S)
if not m: print("{}"); raise SystemExit
print(json.dumps(json.loads(m.group(0))))' <<<"${out}"
}

assert_mode() {
  local want="$1" state i
  for i in $(seq 1 50); do
    state=$(state_json)
    if python3 -c 'import sys,json; d=json.loads(sys.argv[1]); want=sys.argv[2];\
assert d.get("effective_mode")==want, d' "${state}" "${want}" >/dev/null 2>&1; then
      pass "effective_mode=${want}"
      return 0
    fi
    sleep 0.1
  done
  fail "effective_mode expected ${want}, got ${state}"
}

assert_speed() {
  local want="$1" out val
  out=$(timeout 5 ros2 topic echo /planning/speed_limit --once 2>/dev/null || true)
  val=$(python3 -c 'import sys,re
s=sys.stdin.read(); m=re.search(r"data:\s*([0-9.]+)",s); print(m.group(1) if m else "nan")' <<<"${out}")
  python3 -c 'import sys; a=float(sys.argv[1]); b=float(sys.argv[2]);\
assert abs(a-b)<1e-3, (a,b)' "${val}" "${want}" || fail "speed_limit expected ${want}, got ${val}"
  pass "speed_limit=${want}"
}

publish_mode() {
  local value="$1"
  for _ in $(seq 1 50); do
    if ros2 topic info /planning/terrain_speed_mode 2>/dev/null | grep -qE 'Subscription count: [1-9]'; then
      break
    fi
    sleep 0.1
  done
  timeout 5 ros2 topic pub --times 50 --rate 20 \
    --qos-durability transient_local --qos-reliability reliable \
    /planning/terrain_speed_mode std_msgs/msg/UInt8 "{data: ${value}}"
}

echo "启动仿真栈：${SCENARIO_ROBOT}"
setsid ros2 launch scan_planner run_sim.launch.py \
  navi_mode:=1 robot:="${SCENARIO_ROBOT}" use_gpu:=false obstacle_number:=0 \
  auto_enable:=false >"${LOG}" 2>&1 &
LAUNCH_PID=$!
wait_ready || { tail -40 "${LOG}" >&2; fail "仿真栈/服务未就绪"; }

# 初始 AUTO
assert_mode AUTO
assert_speed 1.0

# SetBool 关闭：回执必须说明最终模式
resp=$(timeout 8 ros2 service call /local_planner/set_terrain_speed_enable \
  std_srvs/srv/SetBool "{data: false}" 2>&1 || true)
grep -q 'success=True' <<<"${resp}" || fail "SetBool(false) 未返回 success=True: ${resp}"
grep -q 'mode=OFF' <<<"${resp}" || fail "SetBool(false) 回执未说明 mode=OFF: ${resp}"
sleep 0.3
assert_mode OFF
assert_speed 1.0
pass "SetBool false 回执/生效"

# 模式话题：FORCE_STAIR / OFF / AUTO
publish_mode 3 >/dev/null 2>&1 || fail "发布 FORCE_STAIR 失败"
sleep 0.3
assert_mode FORCE_STAIR
assert_speed 0.5
pass "FORCE_STAIR 生效"

publish_mode 2 >/dev/null 2>&1 || fail "发布 FORCE_FLAT 失败"
sleep 0.3
assert_mode FORCE_FLAT
assert_speed 1.0
pass "FORCE_FLAT 生效"

publish_mode 1 >/dev/null 2>&1 || fail "发布 OFF 失败"
sleep 0.3
assert_mode OFF
assert_speed 1.0
pass "OFF 生效"

publish_mode 0 >/dev/null 2>&1 || fail "发布 AUTO 失败"
sleep 0.3
assert_mode AUTO

# 遥控器 Bool 去抖：false 后 50ms 内 true 应被忽略，保持 OFF
timeout 8 python3 "${WS}/tools/terrain_speed_key_toggle.py" false true --interval 0.05 >/dev/null 2>&1 || fail "Bool 去抖测试发布失败"
sleep 0.4
assert_mode OFF
timeout 8 python3 "${WS}/tools/terrain_speed_key_toggle.py" true --interval 0.05 >/dev/null 2>&1 || fail "Bool 恢复发布失败"
sleep 0.4
assert_mode AUTO
pass "遥控器 Bool 上升沿/去抖"

# 动态参数：非法值必须失败并给出原因
BAD_OUT="${ROS_LOG_DIR}/terrain_bad_param.out"
timeout 8 ros2 param set --no-daemon /scan_planner_node fsm.speed_stair 2.0 >"${BAD_OUT}" 2>&1 || true
BAD_VAL=$(timeout 8 ros2 param get --no-daemon /scan_planner_node fsm.speed_stair 2>&1 || true)
if grep -q '2.0' <<<"${BAD_VAL}"; then
  fail "非法 fsm.speed_stair=2.0 被接受"
fi
grep -q 'speed_stair' "${BAD_OUT}" || fail "非法参数未返回具体原因: $(cat "${BAD_OUT}")"
pass "非法参数被拒绝并返回原因"

# 原子设置四个限值
timeout 8 ros2 service call /scan_planner_node/set_parameters_atomically \
  rcl_interfaces/srv/SetParametersAtomically \
  "{parameters: [{name: fsm.speed_flat, value: {type: 3, double_value: 0.9}}, {name: fsm.speed_stair, value: {type: 3, double_value: 0.4}}, {name: fsm.acc_flat, value: {type: 3, double_value: 1.2}}, {name: fsm.acc_stair, value: {type: 3, double_value: 0.8}}]}" \
  > /tmp/terrain_atomic.out 2>&1 || fail "SetParametersAtomically 调用失败"
grep -q 'successful=True' /tmp/terrain_atomic.out || fail "SetParametersAtomically 未成功: $(cat /tmp/terrain_atomic.out)"
pass "SetParametersAtomically 成功"

publish_mode 3 >/dev/null 2>&1
sleep 0.3
assert_mode FORCE_STAIR
assert_speed 0.4
pass "运行时 speed_stair=0.4 生效"

# 恢复默认，避免污染后续测试
timeout 8 ros2 service call /scan_planner_node/set_parameters_atomically \
  rcl_interfaces/srv/SetParametersAtomically \
  "{parameters: [{name: fsm.speed_flat, value: {type: 3, double_value: 1.0}}, {name: fsm.speed_stair, value: {type: 3, double_value: 0.5}}, {name: fsm.acc_flat, value: {type: 3, double_value: 1.5}}, {name: fsm.acc_stair, value: {type: 3, double_value: 1.0}}]}" \
  >/dev/null 2>&1 || true
publish_mode 0 >/dev/null 2>&1 || true

echo "全部地形速度接口仿真检查通过"
