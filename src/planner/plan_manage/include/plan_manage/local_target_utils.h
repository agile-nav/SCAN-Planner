#ifndef PLAN_MANAGE_LOCAL_TARGET_UTILS_H
#define PLAN_MANAGE_LOCAL_TARGET_UTILS_H

// ============================================================================
// 文件：include/plan_manage/local_target_utils.h
//
// getLocalTarget 的纯算法部分：不依赖 ROS、TF、栅格地图和 FSM 状态。
// 这样可以用 gtest 直接覆盖“前视距离超图 / 前视点被占 / 兜底点太近”等分支。
// ============================================================================
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

#include <Eigen/Core>

namespace scan_planner
{
using PositionFn = std::function<Eigen::Vector3d(double)>;
using AcceptFn = std::function<bool(const Eigen::Vector3d &, double)>;

// 前视距离夹紧：不能超过局部地图可信范围（min(range) - 机器人半径）。
// 保持原 getLocalTarget 的行为：只有 usable > min_horizon 时才夹紧。
inline double clampLocalHorizon(double requested, double range_x, double range_y,
                                double radius, double min_horizon = 0.5)
{
  double horizon = requested;
  const double usable = std::min(range_x, range_y) - radius;
  if (usable > min_horizon)
    horizon = std::min(horizon, usable);
  return std::max(min_horizon, horizon);
}

struct PathProjection
{
  double t_proj{0.0};
  double min_dist{std::numeric_limits<double>::infinity()};
};

// 沿全局路径找到离起点最近的采样时刻，避免轨迹回绕时取错段。
//   planar=false 时按 3D 距离匹配（保留原有行为，便于在回环/层叠路径上区分分支）；
//   planar=true  时只按 XY 匹配，z 不参与，用于 mode3 把起点 z 接到参考高度。
inline PathProjection projectOntoPath(const PositionFn &path, double duration,
                                      double t_step, const Eigen::Vector3d &start,
                                      bool planar = false)
{
  PathProjection result;
  if (!path || t_step <= 0.0 || duration <= 0.0)
    return result;
  for (double t = 0.0; t < duration; t += t_step)
  {
    const Eigen::Vector3d point = path(t);
    const double dist = planar ? (point.head<2>() - start.head<2>()).norm()
                               : (point - start).norm();
    if (dist < result.min_dist)
    {
      result.min_dist = dist;
      result.t_proj = t;
    }
  }
  return result;
}

// 把起点 z 对齐到“参考路径在当前 XY 处的参考高度”——mode3 局部规划的统一约定。
//   XY 保持调用方传入的真实值；只改 start.z()，z 不参与投影匹配。
inline bool setStartHeightFromReferencePathXY(const PositionFn &path, double duration,
                                               double t_step, Eigen::Vector3d &start)
{
  const PathProjection projection = projectOntoPath(path, duration, t_step, start, true);
  if (!std::isfinite(projection.min_dist))
    return false;
  const Eigen::Vector3d reference = path(projection.t_proj);
  if (!reference.allFinite())
    return false;
  start.z() = reference.z();
  return true;
}

struct LocalTarget
{
  bool found{false};
  double t{0.0};
  Eigen::Vector3d point{Eigen::Vector3d::Zero()};
};

// 从 t_proj 沿路径前进 horizon 弧长，取该点作为局部目标。
// 若走完整条路径仍不够 horizon，返回 found=false，point=end_point，t=duration。
inline LocalTarget findForwardTarget(const PositionFn &path, double duration,
                                     double t_proj, double horizon, double t_step,
                                     const Eigen::Vector3d &end_point)
{
  LocalTarget result;
  result.t = duration;
  result.point = end_point;
  if (!path || t_step <= 0.0 || duration <= t_proj)
    return result;

  double total_dist = 0.0;
  Eigen::Vector3d prev = path(t_proj);
  for (double t = t_proj; t < duration; t += t_step)
  {
    const Eigen::Vector3d pos = path(t);
    total_dist += (pos - prev).norm();
    if (total_dist >= horizon)
    {
      result.found = true;
      result.t = t;
      result.point = pos;
      return result;
    }
    prev = pos;
  }
  return result;
}

// 替代点不能贴着机器人；全局终点例外（即使很近也是合法到达）。
inline bool targetFarEnough(const Eigen::Vector3d &point, double t, double duration,
                            const Eigen::Vector3d &start, double min_target_dist)
{
  if (t >= duration - 1e-3)
    return true;
  return (point - start).head<2>().norm() >= min_target_dist;
}

// 规划器提前判断是否已到局部目标：只看 XY 平面距离，忽略 z 偏置。
// 阈值 0.10m；z 方向的定位误差不应影响平面上的 close_to_goal 判定。
inline constexpr double kCloseToGoalDistXY = 0.1;

inline bool closeToGoal2D(const Eigen::Vector3d &start,
                          const Eigen::Vector3d &target,
                          double threshold = kCloseToGoalDistXY)
{
  return (start.head<2>() - target.head<2>()).norm() < threshold;
}

// 局部目标被占时的回退搜索限制。
//   A2：max_arc_distance 限制“从原局部目标沿全局路径”的 3D 弧长，
//       不再允许沿整条全局轨迹搜索到远处/另一层。
//   A3：max_z_span 限制候选点相对原目标的 z 差；max_z_step 限制相邻
//       路径采样点之间的 z 跳变。两者 <=0 表示关闭对应检查。
//   A4：在窗口内收集所有可接受候选，选离原目标最近的那个，而不是
//       遇到“前方第一个”就返回。
struct FallbackLimits
{
  double max_arc_distance{1.5}; // m，沿全局路径的 3D 弧长上限；<=0 关闭 fallback
  double max_z_span{0.8};      // m，候选点相对原目标的 z 差上限；<=0 不限制
  double max_z_step{0.30};     // m，相邻采样点的 z 跳变上限；<=0 不限制
};

// 前视点被占时，在 target_t 附近的受限窗口内找可接受的替代点。
// 向后搜索不能越过 t_proj；返回 found=false 表示 no_free_target。
inline LocalTarget findFallbackTarget(const PositionFn &path, double duration,
                                      double t_proj, double target_t, double t_step,
                                      const AcceptFn &acceptable,
                                      const Eigen::Vector3d &end_point,
                                      const FallbackLimits &limits = FallbackLimits{})
{
  LocalTarget result;
  result.t = target_t;
  result.point = end_point;
  if (!path || !acceptable || t_step <= 0.0 ||
      !std::isfinite(limits.max_arc_distance) || limits.max_arc_distance <= 0.0)
    return result;

  const Eigen::Vector3d target_pt = path(target_t);
  const double t_min = std::max(0.0, t_proj);
  const bool use_z_span = std::isfinite(limits.max_z_span) && limits.max_z_span > 0.0;
  const bool use_z_step = std::isfinite(limits.max_z_step) && limits.max_z_step > 0.0;

  LocalTarget best;
  double best_dist2 = std::numeric_limits<double>::infinity();

  auto consider = [&](const Eigen::Vector3d &pt, double t) {
    if (use_z_span && std::abs(pt.z() - target_pt.z()) > limits.max_z_span)
      return;
    if (!acceptable(pt, t))
      return;
    const double dist2 = (pt - target_pt).squaredNorm();
    if (!best.found || dist2 < best_dist2)
    {
      best.found = true;
      best.t = t;
      best.point = pt;
      best_dist2 = dist2;
    }
  };

  // 原目标自身也参与比较（调用方通常只在它被占时才走到这里）。
  consider(target_pt, target_t);

  // 向前搜索：累计 3D 弧长，超出窗口立即停止。
  {
    Eigen::Vector3d prev = target_pt;
    double arc = 0.0;
    for (double t = target_t + t_step; t <= duration + 1e-9; t += t_step)
    {
      const double tc = std::min(t, duration);
      const Eigen::Vector3d pt = path(tc);
      if (use_z_step && std::abs(pt.z() - prev.z()) > limits.max_z_step)
        break;
      arc += (pt - prev).norm();
      if (arc > limits.max_arc_distance + 1e-9)
        break;
      consider(pt, tc);
      prev = pt;
      if (tc >= duration - 1e-9)
        break;
    }
  }

  // 向后搜索：同样累计弧长；下界是 t_proj，不能退到机器人身后。
  {
    Eigen::Vector3d prev = target_pt;
    double arc = 0.0;
    for (double t = target_t - t_step; t >= t_min - 1e-9; t -= t_step)
    {
      const double tc = std::max(t, t_min);
      const Eigen::Vector3d pt = path(tc);
      if (use_z_step && std::abs(pt.z() - prev.z()) > limits.max_z_step)
        break;
      arc += (pt - prev).norm();
      if (arc > limits.max_arc_distance + 1e-9)
        break;
      consider(pt, tc);
      prev = pt;
      if (tc <= t_min + 1e-9)
        break;
    }
  }

  return best.found ? best : result;
}
}  // namespace scan_planner

#endif  // PLAN_MANAGE_LOCAL_TARGET_UTILS_H
