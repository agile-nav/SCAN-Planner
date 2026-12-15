// 中文导读：参考高度查询：按参考折线的水平投影匹配高度，避免 A* 使用与局部轨迹不一致的 z。
//
// 契约：
//   - path 是世界系三维折线；调用方需保证至少有两个点。
//   - xy 为查询点。先在所有 XY 线段中找水平距离最近的一段，再把查询点投影到
//     该段，用投影比例在段两端的 z 之间插值。
//   - 返回值只是该 XY 处的查询高度，不修改 XY，也不改变最终轨迹的 z。

#ifndef PATH_SEARCHING_REFERENCE_HEIGHT_H_
#define PATH_SEARCHING_REFERENCE_HEIGHT_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <limits>
#include <vector>

// 返回参考路径在查询 XY 处的分段线性高度。
inline double referenceHeightAtXY(const std::vector<Eigen::Vector3d> &path,
                                  const Eigen::Vector2d &xy)
{
  if (path.empty())
    return 0.0;

  double best_dist2 = std::numeric_limits<double>::infinity();
  double height = path.front()(2);
  for (size_t i = 1; i < path.size(); ++i)
  {
    const Eigen::Vector2d from = path[i - 1].head<2>();
    const Eigen::Vector2d delta = path[i].head<2>() - from;
    const double len2 = delta.squaredNorm();
    const double ratio = len2 > 1e-10
        ? std::max(0.0, std::min(1.0, (xy - from).dot(delta) / len2))
        : 0.0;
    const double dist2 = (xy - from - ratio * delta).squaredNorm();
    if (dist2 < best_dist2)
    {
      best_dist2 = dist2;
      height = path[i - 1](2) + ratio * (path[i](2) - path[i - 1](2));
    }
  }
  return height;
}

// 把一组初始路径采样点的 z 统一改成参考路径高度，并保持起终点约束：
//   - 行内每个点只改 z，不改变随机/guide 的 XY；
//   - 首点 z 取实际起点；末点用实际局部目标；
//   - reference_path 至少需要 2 个点，points 至少需要 2 个点。
// 返回 false 表示输入不足，调用方应按“无参考高度”处理。
inline bool applyReferenceHeightToInitialPath(
    std::vector<Eigen::Vector3d> &points,
    const std::vector<Eigen::Vector3d> &reference_path,
    const Eigen::Vector3d &start_pt,
    const Eigen::Vector3d &target_pt)
{
  if (points.size() < 2 || reference_path.size() < 2)
    return false;
  for (auto &point : points)
    point(2) = referenceHeightAtXY(reference_path, point.head<2>());
  points.front()(2) = start_pt(2);
  points.back() = target_pt;
  return true;
}

#endif  // PATH_SEARCHING_REFERENCE_HEIGHT_H_
