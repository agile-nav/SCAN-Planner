// ============================================================================
// 文件：include/pattern_utils.h
//
// 【这个文件是干什么的】
//   向极坐标深度图写一个“花纹点”。Avia 花纹会一次写中心 ±n*linestep 多行，
//   旧实现只夹取了中心 y，偏移后的行号可能越界。
// ============================================================================
#ifndef LOCAL_SENSING_PATTERN_UTILS_H
#define LOCAL_SENSING_PATTERN_UTILS_H

#include <Eigen/Core>

namespace scan_planner
{
inline void setPatternPoint(Eigen::MatrixXf &pattern, int x, int y)
{
  if (x < 0 || x >= pattern.rows() || y < 0 || y >= pattern.cols())
    return;
  pattern(x, y) = 2.0f;
}
}  // namespace scan_planner

#endif  // LOCAL_SENSING_PATTERN_UTILS_H
