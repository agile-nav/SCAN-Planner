// ============================================================================
// 文件：include/plan_env/depth_projection_utils.h
//
// 【这个文件是干什么的】
//   计算深度图反投影需要预留的点数容量。原实现把容量硬编码成 640×480，
//   当相机分辨率更大（848×480、1280×720）时 md_.proj_points_ 会越界写。
//
// 【为什么单独抽出来】
//   这是纯整数计算，可以直接用 gtest 覆盖“大分辨率容量必须大于旧硬编码值”、
//   “非法分辨率返回 0”等边界，不需要启动 ROS 节点。
// ============================================================================
#ifndef PLAN_ENV_DEPTH_PROJECTION_UTILS_H
#define PLAN_ENV_DEPTH_PROJECTION_UTILS_H

#include <cstddef>

namespace scan_planner
{
// 按采样步长 skip 扫描 cols×rows 的深度图，最多会访问多少个像素。
//   skip<=0 或尺寸非正 → 0（调用方应先钳位 skip>=1）。
inline std::size_t depthProjectionCapacity(int cols, int rows, int skip)
{
  if (cols <= 0 || rows <= 0 || skip <= 0)
    return 0;
  const std::size_t x = (static_cast<std::size_t>(cols) + skip - 1) / skip;
  const std::size_t y = (static_cast<std::size_t>(rows) + skip - 1) / skip;
  return x * y;
}
// 深度像素分类：0 和无回波/无效值一律 unknown，不能当成“前方没有障碍”。
enum class DepthPixelAction
{
  IgnoreUnknown,
  FreeAtMaxRange,
  Measured,
};

inline DepthPixelAction classifyDepthPixel(uint16_t raw_depth, double depth_m,
                                           double min_dist, double max_dist)
{
  if (raw_depth == 0 || depth_m < min_dist)
    return DepthPixelAction::IgnoreUnknown;
  if (depth_m > max_dist)
    return DepthPixelAction::FreeAtMaxRange;
  return DepthPixelAction::Measured;
}
}  // namespace scan_planner

#endif  // PLAN_ENV_DEPTH_PROJECTION_UTILS_H
