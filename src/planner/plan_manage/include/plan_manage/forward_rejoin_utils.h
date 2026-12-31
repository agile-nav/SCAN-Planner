#ifndef PLAN_MANAGE_FORWARD_REJOIN_UTILS_H
#define PLAN_MANAGE_FORWARD_REJOIN_UTILS_H

// ============================================================================
// 文件：include/plan_manage/forward_rejoin_utils.h
//
// mode3 guide 的“投影前方 M + 参考点自适应混合”纯算法部分：
//   - 起点取实际 odom 位置，投影点取参考路径上的最近点；
//   - 在投影前方选一个参考点 M，M 只是初始轨迹点集中的一个普通点；
//   - 把 M 之前的参考点按权重向实际起点偏移，M 之后保持原参考；
//   - 不在这里做 A*、碰撞检查或轨迹优化。
//
// 这些函数不依赖 ROS、TF 或地图，便于直接单测。
// ============================================================================

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <Eigen/Core>

namespace scan_planner
{

struct ForwardRejoinSelection
{
  int merge_index{-1};              // M 在参考点列表中的下标
  double lateral_distance{0.0};     // 实际起点到参考第一个点的 XY 距离
  double required_lookahead{0.0};   // 计算得到的所需前向弧长
  double merge_arc_length{0.0};     // 从参考第一个点到 M 的累计 XY 弧长
};

// 给定横向偏差，计算前方最小前视弧长：
//   L = max(L_min, d_lat / tan(theta_max))
// 这样在局部直道近似下，起点指向 M 的方向与参考前进方向的夹角在
// theta_max 量级；L_min 是“即使无偏差也至少要向前看多少”的下界。
inline double forwardRejoinRequiredLookahead(double lateral_distance,
                                             double min_lookahead,
                                             double max_angle_rad)
{
  const double lateral = std::isfinite(lateral_distance)
                             ? std::max(0.0, lateral_distance)
                             : 0.0;
  const double min_look = std::isfinite(min_lookahead)
                              ? std::max(0.0, min_lookahead)
                              : 0.0;
  // 角度只用于计算距离，限制在合理范围内，避免 tan 在 90 度附近爆炸。
  const double angle = std::clamp(max_angle_rad, 0.01, 1.55);
  const double from_angle = lateral / std::tan(angle);
  return std::max(min_look, from_angle);
}

// 在参考点列表中选前方 M。
//   reference_points: [P, ..., local target]，按参考前进方向排列；
//   actual_start: 实际 odom 起点；
//   M 必须满足：i >= 1、不是最后一个点（local target）、累计弧长 >= L。
// 这些条件只在选点阶段生效；选完之后 M 没有特殊约束。
inline bool selectForwardRejoin(const std::vector<Eigen::Vector3d> &reference_points,
                                const Eigen::Vector3d &actual_start,
                                double min_lookahead,
                                double max_angle_rad,
                                ForwardRejoinSelection &selection)
{
  selection = ForwardRejoinSelection{};
  if (reference_points.size() < 3)
    return false;

  selection.lateral_distance =
      (actual_start.head<2>() - reference_points.front().head<2>()).norm();
  selection.required_lookahead =
      forwardRejoinRequiredLookahead(selection.lateral_distance,
                                     min_lookahead, max_angle_rad);

  double arc = 0.0;
  for (std::size_t i = 1; i + 1 < reference_points.size(); ++i)
  {
    arc += (reference_points[i] - reference_points[i - 1]).head<2>().norm();
    if (arc + 1e-9 >= selection.required_lookahead)
    {
      selection.merge_index = static_cast<int>(i);
      selection.merge_arc_length = arc;
      return true;
    }
  }
  return false;
}

// 把参考点 [P, M] 向实际起点偏移，生成整条局部轨迹的初始点集：
//   Q_i.xy = B_i.xy + w_i * (S.xy - P.xy)
//   u_i = l_i / l_M,  w_i = (1 - u_i)^weight_power
//   out = [S, Q_1, ..., Q_m(=M), B_{m+1}, ..., local target]
// M 处 w=0，且在 M 处权重导数为 0；M 之后的参考点保持不变。
// 这里只改变初始点集的 XY，z 保持参考采样点的值；M 在后续没有特殊处理。
inline bool blendForwardRejoin(const std::vector<Eigen::Vector3d> &reference_points,
                               const Eigen::Vector3d &actual_start,
                               const ForwardRejoinSelection &selection,
                               double weight_power,
                               std::vector<Eigen::Vector3d> &out)
{
  out.clear();
  if (reference_points.size() < 3 || selection.merge_index <= 0 ||
      selection.merge_index + 1 >= static_cast<int>(reference_points.size()))
    return false;

  const int merge_index = selection.merge_index;
  const double power = std::isfinite(weight_power)
                           ? std::max(0.1, weight_power)
                           : 2.0;
  const Eigen::Vector2d delta =
      (actual_start.head<2>() - reference_points.front().head<2>());

  std::vector<double> arc(reference_points.size(), 0.0);
  for (std::size_t i = 1; i < reference_points.size(); ++i)
    arc[i] = arc[i - 1] +
             (reference_points[i] - reference_points[i - 1]).head<2>().norm();

  const double arc_m = arc[static_cast<std::size_t>(merge_index)];
  if (!(arc_m > 1e-9))
    return false;

  auto append_unique = [&](const Eigen::Vector3d &pt) {
    if (!pt.allFinite())
      return;
    if (!out.empty() && (out.back() - pt).norm() < 1e-3)
      return;
    out.push_back(pt);
  };

  append_unique(actual_start);
  for (int i = 1; i <= merge_index; ++i)
  {
    Eigen::Vector3d p = reference_points[static_cast<std::size_t>(i)];
    const double u = std::clamp(
        arc[static_cast<std::size_t>(i)] / arc_m, 0.0, 1.0);
    const double w = std::pow(1.0 - u, power);
    p.head<2>() += w * delta;
    append_unique(p);
  }
  for (std::size_t i = static_cast<std::size_t>(merge_index) + 1;
       i < reference_points.size(); ++i)
    append_unique(reference_points[i]);

  return !out.empty();
}

}  // namespace scan_planner

#endif
