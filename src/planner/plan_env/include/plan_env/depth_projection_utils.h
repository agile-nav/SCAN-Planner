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

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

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

// ---------------------------------------------------------------------------
// 把 sensor_msgs/Image 的原始数据解码成"16UC1 原始单位"的紧凑缓冲。
//
//   这是 cv_bridge + cv::Mat 的替代品：原来 plan_env 为了把深度图从 ROS 消息
//   变成能按行读的二维数组，拉进了 cv_bridge 和整套 OpenCV；其实只用到
//   "16UC1 按行拷贝"与"32FC1 米 → 整数单位"两件事，几十行就够。
//
//   语义与原来的 cv_bridge::toCvCopy + convertTo(CV_16UC1, scale) 保持一致：
//     · 16UC1：逐行 memcpy，丢弃 step 里的行尾填充；
//     · 32FC1：uint16 = clamp(round(米 × scale))，NaN/Inf 记 0（= 无回波/未知，
//       与 classifyDepthPixel 的"0 是未知不是自由"口径一致）。
//
//   返回 false 表示编码/尺寸/数据长度不支持，调用方应整帧丢弃。
// ---------------------------------------------------------------------------
inline bool decodeDepthImage(const std::string &encoding, const uint8_t *data, std::size_t size,
                             uint32_t width, uint32_t height, uint32_t step,
                             double scale, std::vector<uint16_t> &out)
{
  out.clear();
  if (data == nullptr || width == 0 || height == 0 || step == 0)
    return false;

  const bool is_u16 = (encoding == "16UC1");
  const bool is_f32 = (encoding == "32FC1");
  if (!is_u16 && !is_f32)
    return false;
  // 32FC1 需要正的缩放系数才能换算成整数单位；16UC1 不需要 scale
  if (is_f32 && (!std::isfinite(scale) || scale <= 0.0))
    return false;

  const std::size_t row_bytes = static_cast<std::size_t>(width) * (is_u16 ? 2u : 4u);
  if (step < row_bytes)
    return false;
  if (size < static_cast<std::size_t>(step) * height)
    return false;

  const std::size_t pixels = static_cast<std::size_t>(width) * height;
  out.resize(pixels);
  for (uint32_t v = 0; v < height; ++v)
  {
    const uint8_t *row = data + static_cast<std::size_t>(v) * step;
    uint16_t *dst = out.data() + static_cast<std::size_t>(v) * width;
    if (is_u16)
    {
      std::memcpy(dst, row, static_cast<std::size_t>(width) * sizeof(uint16_t));
      continue;
    }
    for (uint32_t u = 0; u < width; ++u)
    {
      float metres = 0.0f;
      std::memcpy(&metres, row + static_cast<std::size_t>(u) * sizeof(float), sizeof(float));
      double units = static_cast<double>(metres) * scale;
      if (!std::isfinite(units))
        units = 0.0;
      units = std::clamp(units, 0.0, 65535.0);
      dst[u] = static_cast<uint16_t>(std::lround(units));
    }
  }
  return true;
}
}  // namespace scan_planner

#endif  // PLAN_ENV_DEPTH_PROJECTION_UTILS_H
