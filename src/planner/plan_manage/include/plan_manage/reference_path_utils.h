// ============================================================================
// 文件：include/plan_manage/reference_path_utils.h
//
// 【这个文件是干什么的】
//   navi_mode=3（参考路径模式）用到的两个纯函数工具，都围绕“外部给的一条路径”：
//     transformReferencePath    把整条路径从一个坐标系搬到另一个坐标系
//     prepareReferenceWaypoints 把路径消息整理成规划器内部用的三维航点序列
//
// 【为什么需要坐标系变换】
//   外部给（或自带发布器给）的参考路径，往往写在地图系/参考系下；
//   而规划与建图都在 world 系里做，所以必须先整体乘上“参考系 → world”的变换。
//
// 【为什么需要整理航点】
//   一条路径可能有几百上千个点，直接拿去规划又慢又没必要；
//   这里会按最小间距抽稀，并统一抬高 body_height（外部给的是地面高度）。
//
// 【错误信息怎么传】
//   两个函数失败时都会把原因写进 error（不关心就传 nullptr），方便上层打日志。
// ============================================================================
#ifndef PLAN_MANAGE_REFERENCE_PATH_UTILS_H
#define PLAN_MANAGE_REFERENCE_PATH_UTILS_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace scan_planner
{

// 把整条参考路径按 transform 做坐标变换。
// 要求：路径必须带 frame_id，且与 transform.child_frame_id（变换的“源”系）一致；
// 返回时所有点都在 transform.header.frame_id（变换的“目标”系）下。
inline bool transformReferencePath(
    const nav_msgs::msg::Path &path,
    const geometry_msgs::msg::TransformStamped &transform,
    nav_msgs::msg::Path &transformed_path,
    std::string *error = nullptr)
{
  transformed_path = nav_msgs::msg::Path();
  // 路径本身没有坐标系 → 不知道该按什么变换，直接失败
  if (path.header.frame_id.empty())
  {
    if (error) *error = "reference path frame_id is empty";
    return false;
  }
  // 变换缺少源系或目标系 → 无法使用
  if (transform.header.frame_id.empty() || transform.child_frame_id.empty())
  {
    if (error) *error = "reference path transform has an empty frame_id";
    return false;
  }
  // 路径的坐标系必须正好是变换的源系，否则说明拿错了变换
  if (path.header.frame_id != transform.child_frame_id)
  {
    if (error) *error = "reference path frame does not match transform source frame";
    return false;
  }

  // 输出路径的头沿用输入的（只换坐标系名）
  transformed_path.header = path.header;
  transformed_path.header.frame_id = transform.header.frame_id;
  transformed_path.poses.reserve(path.poses.size());
  // 逐点变换
  for (const auto &pose : path.poses)
  {
    geometry_msgs::msg::PoseStamped source_pose = pose;
    // 单个点没写坐标系时，默认与整条路径一致
    if (source_pose.header.frame_id.empty())
      source_pose.header.frame_id = path.header.frame_id;
    // 单个点的坐标系与整条路径不一致 → 拒绝处理（避免结果错位）
    if (source_pose.header.frame_id != path.header.frame_id)
    {
      transformed_path = nav_msgs::msg::Path();
      if (error) *error = "reference path contains poses in mixed frames";
      return false;
    }

    geometry_msgs::msg::PoseStamped transformed_pose;
    tf2::doTransform(source_pose, transformed_pose, transform);
    transformed_pose.header = transformed_path.header;
    transformed_path.poses.push_back(std::move(transformed_pose));
  }
  return true;
}

// 把路径消息整理成规划器内部用的三维航点序列（world 系）。
// body_height：统一抬高的高度（外部给的是地面高度，机器人身体要抬起来）；
// min_distance：抽稀用的最小间距（米），相邻过近的点会被丢掉。
inline bool prepareReferenceWaypoints(
    const nav_msgs::msg::Path &path,
    double body_height,
    double min_distance,
    std::vector<Eigen::Vector3d> &waypoints,
    std::string *error = nullptr)
{
  waypoints.clear();
  // 空路径没有任何意义
  if (path.poses.empty())
  {
    if (error) *error = "reference path is empty";
    return false;
  }
  // 参数合法性检查：高度与间距必须是有限值，间距不能为负
  if (!std::isfinite(body_height) || !std::isfinite(min_distance) || min_distance < 0.0)
  {
    if (error) *error = "body height and minimum distance must be finite and non-negative";
    return false;
  }

  waypoints.reserve(path.poses.size());
  Eigen::Vector3d final_waypoint;   // 路径最后一个点（无论如何都要保留）
  Eigen::Vector3d last_waypoint;    // 上一个被采纳的点，用来算间距
  bool first = true;                // 第一个点无条件采纳

  for (const auto &pose_stamped : path.poses)
  {
    const auto &position = pose_stamped.pose.position;
    // 坐标里出现 NaN/Inf → 整条路径作废（否则会把优化器算崩）
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z))
    {
      waypoints.clear();
      if (error) *error = "reference path contains a non-finite coordinate";
      return false;
    }

    // 外部 /global_path 的 z 约定为地面高度；
    // 这里加 body_height 转成机器人中心高度。
    // 如果外部规划器改为直接给机体中心高度，必须去掉这个偏移。
    Eigen::Vector3d waypoint(position.x, position.y, position.z + body_height);
    final_waypoint = waypoint;
    // 第一个点，或者与上一个采纳点距离够远 → 采纳
    if (first || (waypoint - last_waypoint).norm() >= min_distance)
    {
      waypoints.push_back(waypoint);
      last_waypoint = waypoint;
      first = false;
    }
  }

  // 抽稀可能把最后一个点丢掉，这里补回来（终点很关键，不能缺）
  if ((waypoints.back() - final_waypoint).norm() > 1e-6)
    waypoints.push_back(final_waypoint);

  // 少于两个点无法构成一条参考路径
  if (waypoints.size() < 2)
  {
    waypoints.clear();
    if (error) *error = "reference path requires at least two distinct points";
    return false;
  }
  return true;
}


  // ==========================================================================
  // 全局参考路径的“预算内保形重采样”
  //
  // 背景：mode3 的 /global_path 可能是一条 0.5 m 一个点的稠密长路径。
  //   prepareReferenceWaypoints() 只做 min_distance 抽稀，没有点数上限；
  //   直接送进 PolynomialTraj::minSnapTraj() 时，点数会变成段数，
  //   而 minSnapTraj 当前是稠密矩阵实现，长路径会把回调阻塞到分钟级。
  //
  // 本组函数在“长段插点之后、minSnapTraj 之前”把点列压到预算内：
  //   · 保留首尾点；
  //   · 用 Douglas-Peucker 保拐角/台阶（3D 点到线段距离）；
  //   · 预算不够时自动放大 tolerance，最后用等弧长采样兜底；
  //   · 保证至少 min_segments 段，避免首尾 time *= 2 把总时长放大；
  //   · max_points == 0 时原样返回（关闭开关，行为与旧版完全一致）。
  // ==========================================================================

  // 三维点到线段 ab 的最短距离。
  inline double pointToSegmentDistance3D(const Eigen::Vector3d &p,
                                         const Eigen::Vector3d &a,
                                         const Eigen::Vector3d &b)
  {
    const Eigen::Vector3d ab = b - a;
    const double len2 = ab.squaredNorm();
    if (len2 < 1e-18)
      return (p - a).norm();
    const double t = std::clamp((p - a).dot(ab) / len2, 0.0, 1.0);
    return (p - (a + t * ab)).norm();
  }

  // 迭代版 Douglas-Peucker：保留“到当前弦距离 > tolerance”的点。
  // 用显式栈而不是递归，避免上千点时递归过深。
  inline void douglasPeucker(const std::vector<Eigen::Vector3d> &input,
                             double tolerance,
                             std::vector<Eigen::Vector3d> &output)
  {
    output.clear();
    const std::size_t n = input.size();
    if (n == 0)
      return;
    if (n <= 2)
    {
      output = input;
      return;
    }

    std::vector<char> keep(n, 0);
    keep.front() = 1;
    keep.back() = 1;
    std::vector<std::pair<std::size_t, std::size_t>> stack;
    stack.emplace_back(0, n - 1);

    while (!stack.empty())
    {
      const auto range = stack.back();
      stack.pop_back();
      const std::size_t first = range.first;
      const std::size_t last = range.second;
      if (last <= first + 1)
        continue;

      double max_distance = -1.0;
      std::size_t max_index = first;
      for (std::size_t i = first + 1; i < last; ++i)
      {
        const double d = pointToSegmentDistance3D(input[i], input[first], input[last]);
        if (d > max_distance)
        {
          max_distance = d;
          max_index = i;
        }
      }

      // 说明这一段里所有原始点都落在 tolerance 带内，可以直连。
      if (max_distance <= tolerance)
        continue;

      keep[max_index] = 1;
      stack.emplace_back(first, max_index);
      stack.emplace_back(max_index, last);
    }

    output.reserve(n);
    for (std::size_t i = 0; i < n; ++i)
      if (keep[i])
        output.push_back(input[i]);
  }

  // 等弧长兜底采样：保证输出正好 count 个点（首尾强制对齐）。
  inline bool uniformArcLengthSample(const std::vector<Eigen::Vector3d> &input,
                                     std::size_t count,
                                     std::vector<Eigen::Vector3d> &output)
  {
    output.clear();
    if (input.size() < 2 || count < 2)
      return false;

    std::vector<double> arc(input.size(), 0.0);
    for (std::size_t i = 1; i < input.size(); ++i)
    {
      const double segment = (input[i] - input[i - 1]).norm();
      if (!std::isfinite(segment))
        return false;
      arc[i] = arc[i - 1] + segment;
    }
    if (!(arc.back() > 1e-6))
      return false;

    output.reserve(count);
    std::size_t segment = 1;
    for (std::size_t i = 0; i < count; ++i)
    {
      const double distance =
          arc.back() * static_cast<double>(i) / static_cast<double>(count - 1);
      while (segment + 1 < arc.size() && arc[segment] < distance)
        ++segment;
      const double length = arc[segment] - arc[segment - 1];
      const double ratio = length > 1e-12
                               ? std::clamp((distance - arc[segment - 1]) / length, 0.0, 1.0)
                               : 0.0;
      output.push_back(input[segment - 1] + ratio * (input[segment] - input[segment - 1]));
    }
    output.front() = input.front();
    output.back() = input.back();
    return true;
  }

  // 预算内保形重采样。
  //   max_points    : 0 表示关闭；>=2 表示最多点数
  //   min_segments  : 抽稀后至少保留的段数（避免首尾时间加倍放大总时长）
  //   base_tolerance: DP 初始最大偏差(m)；预算不够时自动放大
  // 返回 false 表示输入非法/退化；调用方应把本次全局规划按失败处理。
  inline bool resampleGlobalReferenceWaypoints(
      const std::vector<Eigen::Vector3d> &input,
      std::size_t max_points,
      std::size_t min_segments,
      double base_tolerance,
      std::vector<Eigen::Vector3d> &output,
      double *used_tolerance = nullptr)
  {
    output.clear();
    if (used_tolerance)
      *used_tolerance = 0.0;

    if (input.size() < 2)
      return false;
    for (const auto &point : input)
      if (!point.allFinite())
        return false;

    // 关闭开关，或本来就在预算内：完全保持旧行为。
    if (max_points == 0 || input.size() <= max_points)
    {
      output = input;
      return true;
    }
    if (max_points < 2)
      return false;
    if (!std::isfinite(base_tolerance) || base_tolerance <= 0.0)
      return false;

    double total_length = 0.0;
    for (std::size_t i = 1; i < input.size(); ++i)
      total_length += (input[i] - input[i - 1]).norm();
    if (!(total_length > 1e-6))
      return false;

    const std::size_t min_points =
        std::min(max_points, std::max<std::size_t>(2, min_segments + 1));

    // 1) DP 保形简化；预算不够就逐步放大 tolerance。
    double tolerance = std::max(0.05, base_tolerance);
    std::vector<Eigen::Vector3d> simplified;
    for (int iteration = 0; iteration < 8; ++iteration)
    {
      douglasPeucker(input, tolerance, simplified);
      if (simplified.size() <= max_points)
        break;
      tolerance *= 1.6;
    }

    // 2) 极端情况下 DP 仍超预算 → 等弧长兜底，保证绝不超点数。
    if (simplified.size() > max_points)
    {
      if (!uniformArcLengthSample(input, max_points, simplified))
        return false;
    }

    // 3) 最少段数保护：对最长的段插中点，直到达到 min_points 或预算上限。
    //    只对“确实被抽稀过的输入”执行，短路径在上面的早退分支已经原样返回。
    while (simplified.size() < min_points && simplified.size() < max_points)
    {
      std::size_t longest_index = 0;
      double longest_length = -1.0;
      for (std::size_t i = 0; i + 1 < simplified.size(); ++i)
      {
        const double d = (simplified[i + 1] - simplified[i]).norm();
        if (d > longest_length)
        {
          longest_length = d;
          longest_index = i;
        }
      }
      if (!(longest_length > 1e-6))
        break;
      simplified.insert(
          simplified.begin() + static_cast<std::ptrdiff_t>(longest_index) + 1,
          (simplified[longest_index] + simplified[longest_index + 1]) * 0.5);
    }

    if (simplified.size() < 2 || simplified.size() > max_points)
      return false;

    // 首尾必须与输入完全一致：上层 reference_end_pt_ / mission_goal_pt_ 依赖它。
    simplified.front() = input.front();
    simplified.back() = input.back();
    output.swap(simplified);
    if (used_tolerance)
      *used_tolerance = tolerance;
    return true;
  }

}  // namespace scan_planner

#endif  // PLAN_MANAGE_REFERENCE_PATH_UTILS_H
