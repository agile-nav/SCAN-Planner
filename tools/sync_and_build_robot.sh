#!/usr/bin/env bash
# ============================================================================
# sync_and_build_robot.sh
#
# 在真机上执行：
#   1. 同步 ~/agile_nav_ws/src/SCAN-Planner 到 origin/deploy 最新提交
#   2. 编译 ~/agile_nav_ws 下的 scan_planner 及其依赖（--packages-up-to）
#
# 注意：必须用 --packages-up-to 而不是 --packages-select。
#   只编 scan_planner 会拿"旧的 libplan_env.a"去链接"用新头文件"编出的目标文件；
#   一旦 plan_env 的类布局变了（例如把 cv::Mat 换成 std::vector），
#   链接出的二进制就 ODR/ABI 不一致，启动后 free(): invalid pointer 直接崩。
#   实测：2026-12-01 用 --packages-select 部署 f5a9d16 后，
#   scan_planner_node 在 [map] event=init 之后立刻 abort。
#
# 只做 git fast-forward + colcon build，不启动/重启导航，不发任何控制指令。
#
# 用法：
#   bash ~/sync_and_build_robot.sh
#   bash ~/sync_and_build_robot.sh --branch deploy
#   bash ~/sync_and_build_robot.sh --workspace ~/agile_nav_ws --branch deploy
#   bash ~/sync_and_build_robot.sh --dry-run
#
# 默认：
#   源码仓库: ~/agile_nav_ws/src/SCAN-Planner
#   工作空间: ~/agile_nav_ws
#   分支:     deploy
#   包:       scan_planner
# ============================================================================
set -Eeuo pipefail

WS="${SCAN_WS:-$HOME/agile_nav_ws}"
SRC=""
BRANCH="${SCAN_BRANCH:-deploy}"
PKG="${SCAN_PKG:-scan_planner}"
DRY_RUN=0

usage() {
  sed -n '2,28p' "$0"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --workspace) WS="${2:?缺少工作空间路径}"; shift 2;;
    --src)       SRC="${2:?缺少源码路径}"; shift 2;;
    --branch)    BRANCH="${2:?缺少分支名}"; shift 2;;
    --package)   PKG="${2:?缺少包名}"; shift 2;;
    --dry-run)   DRY_RUN=1; shift;;
    -h|--help)   usage; exit 0;;
    *) echo "未知参数: $1" >&2; usage >&2; exit 2;;
  esac
done

WS="$(eval echo "$WS")"
[[ -n "$SRC" ]] || SRC="$WS/src/SCAN-Planner"
SRC="$(eval echo "$SRC")"

echo "============================================================"
echo " 同步 + 编译"
echo " 工作空间 : $WS"
echo " 源码仓库 : $SRC"
echo " 分支     : $BRANCH"
echo " 包       : $PKG"
echo "============================================================"

[[ -d "$WS" ]] || { echo "[error] 工作空间不存在: $WS" >&2; exit 2; }
[[ -d "$SRC/.git" ]] || { echo "[error] 不是 git 仓库: $SRC" >&2; exit 2; }
command -v git >/dev/null || { echo "[error] 找不到 git" >&2; exit 2; }
command -v colcon >/dev/null || { echo "[error] 找不到 colcon" >&2; exit 2; }
[[ -f /opt/ros/humble/setup.bash ]] || { echo "[error] 找不到 /opt/ros/humble/setup.bash" >&2; exit 2; }

cd "$SRC"

echo "[1/4] 检查工作区状态"
CURRENT_BRANCH="$(git branch --show-current)"
if [[ -z "$CURRENT_BRANCH" ]]; then
  echo "[error] $SRC 处于 detached HEAD；请先切到 $BRANCH" >&2
  exit 3
fi
if [[ "$CURRENT_BRANCH" != "$BRANCH" ]]; then
  echo "[error] 当前分支是 $CURRENT_BRANCH，不是 $BRANCH；为避免合并到错误分支，停止。" >&2
  echo "        git -C $SRC switch $BRANCH" >&2
  exit 3
fi
if ! git diff --quiet || ! git diff --cached --quiet; then
  echo "[error] $SRC 有未提交的 tracked 修改；为避免覆盖，停止。" >&2
  echo "        git -C $SRC status" >&2
  exit 3
fi
echo "       tracked 修改: 无"
echo "       当前提交: $(git log -1 --format='%h %s')"

echo "[2/4] 获取 origin/$BRANCH"
git fetch origin "$BRANCH"
LATEST="$(git rev-parse --short "origin/$BRANCH")"
echo "       origin/$BRANCH: $LATEST"

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[dry-run] 将执行: git merge --ff-only origin/$BRANCH"
  echo "[dry-run] 将执行: colcon build --symlink-install --packages-up-to $PKG"
  exit 0
fi

echo "[3/4] fast-forward 到最新提交"
git merge --ff-only "origin/$BRANCH"
NEW_COMMIT="$(git log -1 --format='%h %s')"
echo "       现在提交: $NEW_COMMIT"

echo "[4/4] 编译 $PKG"
set +u
source /opt/ros/humble/setup.bash
# 真机依赖 underlay；存在才 source，避免路径不存在时直接退出
[[ -f "$HOME/a2_nav_ws/install/setup.bash" ]] && source "$HOME/a2_nav_ws/install/setup.bash"
[[ -f "$WS/install/setup.bash" ]] && source "$WS/install/setup.bash"
set -u

cd "$WS"
colcon build \
  --symlink-install \
  --packages-up-to "$PKG" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

BIN="$WS/install/$PKG/lib/$PKG/${PKG}_node"
echo "============================================================"
echo " 完成"
echo " 源码: $SRC"
echo " 提交: $NEW_COMMIT"
if [[ -f "$BIN" ]]; then
  echo " 二进制: $BIN"
  stat -c ' 时间: %y' "$BIN" || true
else
  echo "[warn] 未找到预期二进制: $BIN"
  echo "       请确认包名/可执行文件名"
fi
echo " 注意: 正在运行的导航进程不会自动加载新二进制，需要下次启动/重启后生效。"
echo "============================================================"
