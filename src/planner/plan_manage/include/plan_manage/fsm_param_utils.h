#ifndef PLAN_MANAGE_FSM_PARAM_UTILS_H
#define PLAN_MANAGE_FSM_PARAM_UTILS_H

namespace scan_planner
{
// max_replan_fail_count 的合法语义是"第几次连续失败开始脱困"，必须 >=1。
//   配置成 0 时 finishProcess() 里的 replan_fail_count_ >= max 会变成每拍成立，
//   导致一启动就反复后撤/急停。启动时统一钳到 1。
inline int sanitizeMaxReplanFailCount(int configured)
{
  return configured < 1 ? 1 : configured;
}
} // namespace scan_planner

#endif // PLAN_MANAGE_FSM_PARAM_UTILS_H
