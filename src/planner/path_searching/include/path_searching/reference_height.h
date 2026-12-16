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

// 把 xy 投影到参考折线的最近 XY 线段上，返回该投影点的 XYZ。
// path 至少需要 2 个点。XY 取线段上的投影位置，Z 取段两端的线性插值。
inline bool projectPointOntoReferencePathXY(const std::vector<Eigen::Vector3d> &path,
                                            const Eigen::Vector2d &xy,
                                            Eigen::Vector3d &projected)
{
  if (path.size() < 2)
    return false;
  double best_dist2 = std::numeric_limits<double>::infinity();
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
      projected(0) = from(0) + ratio * delta(0);
      projected(1) = from(1) + ratio * delta(1);
      projected(2) = path[i - 1](2) + ratio * (path[i](2) - path[i - 1](2));
    }
  }
  return true;
}

// 返回参考路径在查询 XY 处的分段线性高度。
inline double referenceHeightAtXY(const std::vector<Eigen::Vector3d> &path,
                                  const Eigen::Vector2d &xy)
{
  if (path.empty())
    return 0.0;
  if (path.size() == 1)
    return path.front()(2);
  Eigen::Vector3d projected;
  projectPointOntoReferencePathXY(path, xy, projected);
  return projected(2);
}

// 把一组初始路径采样点的 z 改成参考路径高度，并让首点落在参考路径投影上：
//   - 首点取 start_pt 的 XY 在 reference_path 上的最近 XY 投影，Z 取该投影点高度；
//   - 其余点只改 z，不改变随机/guide 的 XY；
//   - 末点用实际局部目标 target_pt；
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
  Eigen::Vector3d projected_start;
  if (!projectPointOntoReferencePathXY(reference_path, start_pt.head<2>(), projected_start))
    return false;
  for (auto &point : points)
    point(2) = referenceHeightAtXY(reference_path, point.head<2>());
  points.front() = projected_start;
  points.back() = target_pt;
  return true;
}

#endif  // PATH_SEARCHING_REFERENCE_HEIGHT_H_
