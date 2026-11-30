// ============================================================================
// 文件：include/fov_utils.h
//
// 【这个文件是干什么的】
//   判断一个方向是否落在传感器竖直视场内。旧写法把比较表达式放进了
//   acos() 里：acos(cos > threshold)，布尔值 0/1 再取 acos，语义完全错误。
//   这里统一做 acos(clamp(cos,-1,1))，并处理零长度向量。
// ============================================================================
#ifndef LOCAL_SENSING_FOV_UTILS_H
#define LOCAL_SENSING_FOV_UTILS_H

#include <algorithm>
#include <cmath>
#include <Eigen/Core>

namespace scan_planner
{
inline bool withinVerticalFov(const Eigen::Vector3d &direction,
                              const Eigen::Vector3d &axis,
                              double half_angle_rad)
{
  const double dir_norm = direction.norm();
  const double axis_norm = axis.norm();
  if (dir_norm < 1e-9 || axis_norm < 1e-9)
    return true;  // 退化方向不额外过滤，避免误删传感器中心点
  const double cos_angle = direction.dot(axis) / (dir_norm * axis_norm);
  return std::acos(std::clamp(cos_angle, -1.0, 1.0)) <= half_angle_rad;
}
}  // namespace scan_planner

#endif  // LOCAL_SENSING_FOV_UTILS_H
