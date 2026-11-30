// ============================================================================
// 文件：include/point_index_utils.h
//
// 【这个文件是干什么的】
//   判断 pcl_render 里的“点索引”属于地图点、动态障碍点还是友机点。
//   pcl_render 用 origin_mapptcount / +100000 两段偏移把三类点拼进同一个
//   vector；旧实现先判 dynamic.enable，导致 dynamic=1 且多机时把友机下标
//   当成 dynobj_points 的索引（约 10 万），越界读。
// ============================================================================
#ifndef LOCAL_SENSING_POINT_INDEX_UTILS_H
#define LOCAL_SENSING_POINT_INDEX_UTILS_H

namespace scan_planner
{
enum class PointIndexSource
{
  Map,
  Dynamic,
  OtherUav,
  Invalid,
};

inline PointIndexSource classifyPointIndex(int index, int map_count,
                                           int dynamic_count, int drone_count)
{
  if (index < 0 || map_count < 0)
    return PointIndexSource::Invalid;
  if (index < map_count)
    return PointIndexSource::Map;
  // 友机点编码固定带 +100000 偏移；必须先于 Dynamic 判断。
  if (drone_count > 1 && index >= map_count + 100000)
    return PointIndexSource::OtherUav;
  if (index - map_count < dynamic_count)
    return PointIndexSource::Dynamic;
  return PointIndexSource::Invalid;
}
}  // namespace scan_planner

#endif  // LOCAL_SENSING_POINT_INDEX_UTILS_H
