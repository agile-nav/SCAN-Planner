// ============================================================================
// 文件：include/plan_manage/trajectory_reuse_utils.h
//
// 【这个文件是干什么的】
//   判断“上一条局部轨迹是否还有足够剩余段可以复用”的纯函数。
//
// 【为什么单独抽出来】
//   reboundReplan() 的 Case B 会从当前轨迹的 t_cur 开始采样，接到新目标上。
//   如果轨迹已经走完（t_cur >= duration），采样循环一次都不会执行，
//   segment_point 为空；后面 segment_point[size-2] 会越界，do-while 也可能
//   因为点云数量永远不足而无限缩小 cps_dist。这个判断是那条危险路径的闸门，
//   单独抽成纯函数后可以用 gtest 覆盖“走完/未开始/正常”三种边界。
// ============================================================================
#ifndef PLAN_MANAGE_TRAJECTORY_REUSE_UTILS_H
#define PLAN_MANAGE_TRAJECTORY_REUSE_UTILS_H

#include <cmath>

namespace scan_planner
{
// t_cur 必须落在 [0, duration - eps) 内，才认为“还有一段可复用的轨迹”。
//   · duration <= eps：没有有效轨迹；
//   · t_cur < 0：时钟回退/轨迹尚未开始；
//   · t_cur >= duration - eps：已经走完，必须重新生成初始路径。
inline bool canReusePreviousTrajectory(double t_cur, double duration, double eps = 1e-3)
{
  if (!std::isfinite(t_cur) || !std::isfinite(duration))
    return false;
  if (duration <= eps)
    return false;
  return t_cur >= 0.0 && t_cur < duration - eps;
}
}  // namespace scan_planner

#endif  // PLAN_MANAGE_TRAJECTORY_REUSE_UTILS_H
