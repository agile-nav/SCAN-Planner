// ============================================================================
// 文件：include/map_generation_utils.h
//
// 【这个文件是干什么的】
//   perlin3D 按 fill 比例取噪声阈值。旧实现直接 count*(1-fill) 后 at()，
//   fill=0 时下标等于 size 会抛 out_of_range，进程直接 terminate。
//   这里把下标夹到 [0, count-1]。
// ============================================================================
#ifndef MOCKAMAP_MAP_GENERATION_UTILS_H
#define MOCKAMAP_MAP_GENERATION_UTILS_H

#include <algorithm>

namespace mocka
{
inline int perlinThresholdIndex(int count, double fill)
{
  if (count <= 0)
    return 0;
  int index = static_cast<int>(static_cast<double>(count) * (1.0 - fill));
  return std::clamp(index, 0, count - 1);
}
}  // namespace mocka

#endif  // MOCKAMAP_MAP_GENERATION_UTILS_H
