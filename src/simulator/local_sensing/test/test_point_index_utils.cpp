// 点索引分类回归：dynamic 开启且多机时，友机下标不能被当成动态点下标。
#include <gtest/gtest.h>
#include <point_index_utils.h>

using scan_planner::PointIndexSource;
using scan_planner::classifyPointIndex;

TEST(PointIndexUtils, DistinguishesMapDynamicAndOtherUav)
{
  const int map_count = 1000;
  const int dyn_count = 50;
  EXPECT_EQ(classifyPointIndex(0, map_count, dyn_count, 1), PointIndexSource::Map);
  EXPECT_EQ(classifyPointIndex(999, map_count, dyn_count, 1), PointIndexSource::Map);
  EXPECT_EQ(classifyPointIndex(1020, map_count, dyn_count, 2), PointIndexSource::Dynamic);
  // dynamic=1 且 drone_count>1：友机下标必须优先归为 OtherUav
  EXPECT_EQ(classifyPointIndex(1000 + 100000 + 7, map_count, dyn_count, 2),
            PointIndexSource::OtherUav);
}

TEST(PointIndexUtils, RejectsOutOfRangeAndInvalid)
{
  EXPECT_EQ(classifyPointIndex(-1, 1000, 50, 2), PointIndexSource::Invalid);
  EXPECT_EQ(classifyPointIndex(1000 + 60, 1000, 50, 1), PointIndexSource::Invalid);
  // drone_count<=1 时不存在 +100000 编码，不能误判成友机
  EXPECT_EQ(classifyPointIndex(1000 + 100000, 1000, 50, 1), PointIndexSource::Invalid);
}
