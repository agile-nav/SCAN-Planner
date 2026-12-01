#!/usr/bin/env bash
# ============================================================================
# record_z_audit.sh —— 一键记录 z 轴链路审计数据
#
# 用法：
#   bash record_z_audit.sh                 # 等定位/里程计出现后开始录，任务结束自动停
#   bash record_z_audit.sh --with-map      # 额外录局部栅格地图（文件会大很多）
#   bash record_z_audit.sh --duration 600  # 最长 600s
#   bash record_z_audit.sh --dry-run       # 只打印将录的话题
#
# 操作者只需要：选择目标点、开始导航。
# 脚本会：
#   1. 等 /tf、/lio/robo/odom、/loc/robo/odom 出现；
#   2. 记录 z 链路全部关键话题（QoS 已配好）；
#   3. 自动保存参数、节点、TF、git 版本；
#   4. 任务结束/停车后自动停止并跑分析。
# ============================================================================
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${SCAN_WS:-$HOME/scan_planner_github_ws}"
ROOT="${Z_AUDIT_ROOT:-$HOME/bags/z_audit_runs}"
WAIT_SEC="${Z_AUDIT_WAIT_SEC:-600}"
DURATION=900
IDLE=25
WITH_MAP=0
DRY_RUN=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --duration) DURATION="${2:?缺少秒数}"; shift 2;;
    --idle) IDLE="${2:?缺少秒数}"; shift 2;;
    --with-map) WITH_MAP=1; shift;;
    --out) ROOT="${2:?缺少目录}"; shift 2;;
    --dry-run) DRY_RUN=1; shift;;
    -h|--help) sed -n '2,25p' "$0"; exit 0;;
    *) echo "未知参数: $1" >&2; exit 2;;
  esac
done

set +u
source /opt/ros/humble/setup.bash
if [[ -f "$WS/install/setup.bash" ]]; then source "$WS/install/setup.bash"; fi
set -u
QOS="$SCRIPT_DIR/z_audit_qos.yaml"
MONITOR="$SCRIPT_DIR/z_audit_monitor.py"
ANALYZE="$SCRIPT_DIR/analyze_z_audit.py"

TOPICS=(
  /tf /tf_static
  /lio/robo/odom /lio/imu/odom
  /loc/robo/odom /loc/imu/odom /loc/status /loc/odom_raw /loc/odom_smooth
  /global_path /local_path /planning/bspline
  /local_planner/status /local_planner/diagnostics
  /global_planner/status /global_planner/raw_map
  /mission/status /goal_3d
  /cmd_vel /motion_enabled
  /self_inflation /body_pose_visual
)
if [[ $WITH_MAP -eq 1 ]]; then
  TOPICS+=(/grid_map/occupancy /grid_map/occupancy_inflate)
fi

echo "============================================================"
echo " z 轴链路审计录制"
echo " 工作空间 : $WS"
echo " 输出目录 : $ROOT"
echo " 最长时长 : ${DURATION}s  空闲停止: ${IDLE}s"
echo " 局部地图 : $([[ $WITH_MAP -eq 1 ]] && echo yes || echo no)"
echo " 话题     : ${#TOPICS[@]} 个"
printf '   %s\n' "${TOPICS[@]}"
echo "============================================================"
if [[ $DRY_RUN -eq 1 ]]; then exit 0; fi

# ---- 等定位/里程计就绪（路径可以稍后才出现） ----
REQUIRED=(/tf /lio/robo/odom /loc/robo/odom)
deadline=$((SECONDS + WAIT_SEC))
while :; do
  now_topics="$(timeout 8 ros2 topic list 2>/dev/null || true)"
  missing=()
  for t in "${REQUIRED[@]}"; do
    grep -qxF "$t" <<< "$now_topics" || missing+=("$t")
  done
  if [[ ${#missing[@]} -eq 0 ]]; then break; fi
  if (( SECONDS >= deadline )); then
    echo "[error] 等待 ${WAIT_SEC}s 后仍缺少: ${missing[*]}" >&2
    echo "        先启动定位/里程计，或增大 Z_AUDIT_WAIT_SEC" >&2
    exit 3
  fi
  echo "[wait] 缺少: ${missing[*]}  (${SECONDS}s/${WAIT_SEC}s)"
  sleep 2
done

RUN="$ROOT/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN/params"
echo "[run] $RUN"
{
  echo "date=$(date -Is)"
  echo "host=$(hostname)"
  echo "user=$(id -un)"
  echo "workspace=$WS"
  echo "git_branch=$(git -C "$WS" branch --show-current 2>/dev/null || true)"
  echo "git_commit=$(git -C "$WS" log -1 --format=%H 2>/dev/null || true)"
  echo "duration=$DURATION idle=$IDLE with_map=$WITH_MAP"
  echo "required=${REQUIRED[*]}"
  echo "topics=${TOPICS[*]}"
} > "$RUN/meta.txt"

# ---- 录包（先启动，参数快照在后台慢慢做，不能阻塞录制） ----
BAG_PID=""
MON_PID=""
cleanup() {
  [[ -n "$MON_PID" ]] && kill "$MON_PID" 2>/dev/null || true
  [[ -n "$BAG_PID" ]] && kill -INT "$BAG_PID" 2>/dev/null || true
  wait "$BAG_PID" 2>/dev/null || true
}
trap cleanup INT TERM

ros2 bag record -o "$RUN/bag" --storage sqlite3 \
  --qos-profile-overrides-path "$QOS" \
  "${TOPICS[@]}" > "$RUN/bag_record.log" 2>&1 &
BAG_PID=$!
sleep 1
python3 "$MONITOR" --max-seconds "$DURATION" --idle-seconds "$IDLE" \
  > "$RUN/monitor.log" 2>&1 &
MON_PID=$!

echo "[record] 开始录制，等待任务结束/停车..."
# 录制已启动后再做参数/TF 快照；只取关键节点，超时短，避免拖慢启动。
NODES="$(timeout 5 ros2 node list 2>/dev/null | grep -E 'scan_planner_node|closed_loop_controller|global_planner|task_manager|super_lio|map_localization' | head -20 || true)"
if [[ -n "$NODES" ]]; then
  while IFS= read -r n; do
    [[ -n "$n" ]] || continue
    safe="$(echo "$n" | sed 's#^/##; s#/#_#g')"
    timeout 5 ros2 param dump "$n" > "$RUN/params/$safe.yaml" 2>/dev/null || true
  done <<< "$NODES"
fi
timeout 8 ros2 topic list > "$RUN/topics.txt" 2>/dev/null || true
timeout 10 ros2 run tf2_tools view_frames > "$RUN/tf_frames.log" 2>&1 || true

wait "$MON_PID"; MON_RC=$?
kill -INT "$BAG_PID" 2>/dev/null || true
wait "$BAG_PID" 2>/dev/null || true
BAG_PID=""
MON_PID=""

# ---- 收尾：参数、bag 信息、自动分析 ----
NODES="$(timeout 10 ros2 node list 2>/dev/null | grep -E 'scan_planner|closed_loop|global_planner|task_manager|super_lio|loc|lio' || true)"
if [[ -n "$NODES" ]]; then
  while IFS= read -r n; do
    [[ -n "$n" ]] || continue
    safe="$(echo "$n" | sed 's#^/##; s#/#_#g')"
    timeout 5 ros2 param dump "$n" > "$RUN/params/${safe}_final.yaml" 2>/dev/null || true
  done <<< "$NODES"
fi
timeout 15 ros2 bag info "$RUN/bag" > "$RUN/bag_info.txt" 2>&1 || true
du -sh "$RUN" > "$RUN/size.txt" 2>/dev/null || true

if [[ -f "$ANALYZE" ]]; then
  echo "[analyze] $RUN"
  python3 "$ANALYZE" "$RUN" > "$RUN/analyze.log" 2>&1 || true
fi

echo "[done] $RUN"
echo "       bag: $RUN/bag"
echo "       info: $RUN/bag_info.txt"
echo "       analysis: $RUN/z_audit_summary.txt (若分析成功)"
