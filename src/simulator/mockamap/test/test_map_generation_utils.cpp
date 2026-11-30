// perlin 阈值下标回归：fill=0/1 不能越界。
#include <gtest/gtest.h>
#include <map_generation_utils.h>

TEST(MapGenerationUtils, ThresholdIndexStaysInRange)
{
  EXPECT_EQ(mocka::perlinThresholdIndex(100, 0.38), 62);
  EXPECT_EQ(mocka::perlinThresholdIndex(100, 0.0), 99);
  EXPECT_EQ(mocka::perlinThresholdIndex(100, 1.0), 0);
  EXPECT_EQ(mocka::perlinThresholdIndex(0, 0.5), 0);
}
