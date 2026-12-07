// ============================================================================
// 文件：include/plan_env/publish_downsample_utils.h
//
// 【这个文件是干什么的】
//   把“地图格子”聚合成“发布点云”的纯计算工具：
//     · 计算发布降采样的步长（多少个 5cm 格子合成一个显示块）；
//     · 统计每个显示块内被占格子的质心；
//     · 按 stride / surface_only / 高度上限收集最终点云。
//
// 【为什么单独抽出来】
//   发布点云是“显示用”的，不应该和地图更新、碰撞检测耦合。
//   这里的逻辑不依赖 ROS 节点、地图缓冲区或回调，可以直接用 gtest 覆盖：
//     · stride 的边界（0、负数、非整数倍、非法值）；
//     · 块索引 / 质心；
//     · 只发外皮时内部格是否被剔除；
//     · 高度过滤。
// ============================================================================
#ifndef PLAN_ENV_PUBLISH_DOWNSAMPLE_UTILS_H
#define PLAN_ENV_PUBLISH_DOWNSAMPLE_UTILS_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

namespace scan_planner
{

// 发布点云的体素步长，单位是“地图格子”。
//   voxel_size <= 0、非有限值、或 <= resolution → 1（保持原分辨率）。
//   否则向上取整，保证输出块不会小于请求的体素尺寸。
//   例如 resolution=0.05：0.10→2，0.11→3，0.15→3。
inline int publishVoxelStride(double resolution, double voxel_size)
{
  if (!std::isfinite(resolution) || resolution <= 0.0 ||
      !std::isfinite(voxel_size) || voxel_size <= 0.0 ||
      voxel_size <= resolution)
    return 1;

  const double stride = std::ceil(voxel_size / resolution);
  if (!std::isfinite(stride) || stride < 1.0)
    return 1;

  constexpr double kMaxStride = 1.0e6;  // 防止异常参数把块数压成 0
  return static_cast<int>(std::min(stride, kMaxStride));
}

// 一个轴向上、按 stride 分组后的块数（向上取整）。
inline int publishBlockCount(int cell_count, int stride)
{
  if (cell_count <= 0 || stride <= 0)
    return 0;
  return (cell_count + stride - 1) / stride;
}

// 每个显示块累加：被占格子的坐标和 + 个数。
//   float 足够：只用于显示，坐标量级 ~10m，块内格子数最多几千。
struct PublishBlockAccum
{
  float sx{0.0f};
  float sy{0.0f};
  float sz{0.0f};
  std::uint32_t count{0};
};

// 可复用的“显示块”网格：避免每次发布都重新分配大数组。
class PublishBlockGrid
{
public:
  // 按地图索引范围和 stride 重新分配块数组；所有块清零。
  void reset(const Eigen::Vector3i &min_idx, const Eigen::Vector3i &max_idx, int stride)
  {
    min_idx_ = min_idx;
    stride_ = std::max(1, stride);
    bx_ = publishBlockCount(max_idx.x() - min_idx.x() + 1, stride_);
    by_ = publishBlockCount(max_idx.y() - min_idx.y() + 1, stride_);
    bz_ = publishBlockCount(max_idx.z() - min_idx.z() + 1, stride_);
    const std::size_t total = static_cast<std::size_t>(bx_) *
                              static_cast<std::size_t>(by_) *
                              static_cast<std::size_t>(bz_);
    blocks_.assign(total, PublishBlockAccum{});
  }

  // 把一个被占格子的世界坐标累加到它所属的显示块；越界输入忽略。
  void addCell(int x, int y, int z, const Eigen::Vector3d &pos)
  {
    const int ix = (x - min_idx_.x()) / stride_;
    const int iy = (y - min_idx_.y()) / stride_;
    const int iz = (z - min_idx_.z()) / stride_;
    if (ix < 0 || ix >= bx_ || iy < 0 || iy >= by_ || iz < 0 || iz >= bz_)
      return;

    PublishBlockAccum &block =
        blocks_[(static_cast<std::size_t>(ix) * static_cast<std::size_t>(by_) +
                 static_cast<std::size_t>(iy)) *
                    static_cast<std::size_t>(bz_) +
                static_cast<std::size_t>(iz)];
    block.sx += static_cast<float>(pos.x());
    block.sy += static_cast<float>(pos.y());
    block.sz += static_cast<float>(pos.z());
    ++block.count;
  }

  // 取某个块的质心；块为空或索引越界返回 false。
  bool centroid(int ix, int iy, int iz, Eigen::Vector3d &out) const
  {
    if (ix < 0 || ix >= bx_ || iy < 0 || iy >= by_ || iz < 0 || iz >= bz_)
      return false;
    const PublishBlockAccum &block =
        blocks_[(static_cast<std::size_t>(ix) * static_cast<std::size_t>(by_) +
                 static_cast<std::size_t>(iy)) *
                    static_cast<std::size_t>(bz_) +
                static_cast<std::size_t>(iz)];
    if (block.count == 0)
      return false;

    const float inv = 1.0f / static_cast<float>(block.count);
    out = Eigen::Vector3d(block.sx * inv, block.sy * inv, block.sz * inv);
    return true;
  }

  // 把所有非空块的质心追加到 points。
  void appendCentroids(std::vector<Eigen::Vector3d> &points) const
  {
    points.reserve(points.size() + blocks_.size());
    for (int ix = 0; ix < bx_; ++ix)
      for (int iy = 0; iy < by_; ++iy)
        for (int iz = 0; iz < bz_; ++iz)
        {
          Eigen::Vector3d center;
          if (centroid(ix, iy, iz, center))
            points.push_back(center);
        }
  }

  int blocksX() const { return bx_; }
  int blocksY() const { return by_; }
  int blocksZ() const { return bz_; }
  int stride() const { return stride_; }
  std::size_t allocatedBlocks() const { return blocks_.size(); }

private:
  Eigen::Vector3i min_idx_{Eigen::Vector3i::Zero()};
  int stride_{1};
  int bx_{0}, by_{0}, bz_{0};
  std::vector<PublishBlockAccum> blocks_;
};

// 收集发布点云：
//   · stride == 1 且 surface_only=false：逐格输出（与旧行为一致）；
//   · stride > 1：每个 stride³ 块只输出一个点，位置是该块内被占格子的质心；
//   · surface_only=true：跳过 6 邻居都被占的内部格子（只保留外皮）；
//   · pos.z > max_point_z 的格子不输出（max_point_z 可传 +inf 关闭）。
//
// occupied(x,y,z) 只负责回答“这个格子是否被占”；越界由本函数先判断。
// blocks 是调用方复用的工作区，避免每次发布都分配大数组。
template <typename OccupiedFn>
std::vector<Eigen::Vector3d> collectVoxelizedCloud(
    const Eigen::Vector3i &min_idx,
    const Eigen::Vector3i &max_idx,
    double resolution,
    double voxel_size,
    bool surface_only,
    double max_point_z,
    OccupiedFn occupied,
    PublishBlockGrid &blocks)
{
  std::vector<Eigen::Vector3d> points;
  if (!std::isfinite(resolution) || resolution <= 0.0)
    return points;

  const int stride = publishVoxelStride(resolution, voxel_size);
  const bool use_blocks = stride > 1;
  if (use_blocks)
    blocks.reset(min_idx, max_idx, stride);

  auto in_bounds = [&](int x, int y, int z) {
    return x >= min_idx.x() && x <= max_idx.x() &&
           y >= min_idx.y() && y <= max_idx.y() &&
           z >= min_idx.z() && z <= max_idx.z();
  };
  auto is_occupied = [&](int x, int y, int z) {
    return in_bounds(x, y, z) && occupied(x, y, z);
  };

  for (int x = min_idx.x(); x <= max_idx.x(); ++x)
    for (int y = min_idx.y(); y <= max_idx.y(); ++y)
      for (int z = min_idx.z(); z <= max_idx.z(); ++z)
      {
        if (!is_occupied(x, y, z))
          continue;

        // 外皮判据：6 邻居都被占 → 内部格。地图边界外按“未占”处理，
        //   所以边界格天然算外皮。
        if (surface_only)
        {
          if (is_occupied(x - 1, y, z) && is_occupied(x + 1, y, z) &&
              is_occupied(x, y - 1, z) && is_occupied(x, y + 1, z) &&
              is_occupied(x, y, z - 1) && is_occupied(x, y, z + 1))
            continue;
        }

        const Eigen::Vector3d pos(
            (static_cast<double>(x) + 0.5) * resolution,
            (static_cast<double>(y) + 0.5) * resolution,
            (static_cast<double>(z) + 0.5) * resolution);
        if (pos.z() > max_point_z)
          continue;

        if (use_blocks)
          blocks.addCell(x, y, z, pos);
        else
          points.push_back(pos);
      }

  if (use_blocks)
    blocks.appendCentroids(points);
  return points;
}

}  // namespace scan_planner

#endif  // PLAN_ENV_PUBLISH_DOWNSAMPLE_UTILS_H
