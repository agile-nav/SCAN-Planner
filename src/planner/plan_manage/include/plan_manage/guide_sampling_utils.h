#ifndef _GUIDE_SAMPLING_UTILS_H_
#define _GUIDE_SAMPLING_UTILS_H_

#include <algorithm>
#include <cmath>

namespace scan_planner
{

// 全局引导采样的空间步长自适应。
// 输入当前空间步长和实际采到的点数；点太少就减小步长，点太多就增大步长。
// 只调整空间步长，时间步长 ts 不在这里参与。
inline double guideAdjustedSpatialStep(double step, int point_count,
                                       int min_points, int max_points,
                                       double min_step, double max_step)
{
  if (min_points < 2) min_points = 2;
  if (max_points < min_points) max_points = min_points;
  if (min_step <= 0.0) min_step = 1e-3;
  if (max_step < min_step) max_step = min_step;

  double adjusted = std::clamp(step, min_step, max_step);
  if (point_count <= 1)
  {
    adjusted = min_step;
  }
  else if (point_count < min_points)
  {
    const double ratio = static_cast<double>(point_count - 1) /
                         static_cast<double>(min_points - 1);
    adjusted *= std::max(0.2, ratio);
  }
  else if (point_count > max_points)
  {
    const double ratio = static_cast<double>(point_count - 1) /
                         static_cast<double>(max_points - 1);
    adjusted *= ratio;
  }
  if (!std::isfinite(adjusted)) adjusted = min_step;
  return std::clamp(adjusted, min_step, max_step);
}

}  // namespace scan_planner

#endif
