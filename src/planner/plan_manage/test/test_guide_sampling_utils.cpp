#include <gtest/gtest.h>

#include "plan_manage/guide_sampling_utils.h"

using scan_planner::guideAdjustedSpatialStep;

TEST(GuideSamplingUtils, TooFewPointsReducesStep)
{
  const double step = guideAdjustedSpatialStep(0.2, 4, 8, 40, 0.05, 0.5);
  EXPECT_LT(step, 0.2);
  EXPECT_GE(step, 0.05);
}

TEST(GuideSamplingUtils, TooManyPointsIncreasesStep)
{
  const double step = guideAdjustedSpatialStep(0.2, 50, 8, 40, 0.05, 0.5);
  EXPECT_GT(step, 0.2);
  EXPECT_LE(step, 0.5);
}

TEST(GuideSamplingUtils, NormalCountKeepsStep)
{
  EXPECT_DOUBLE_EQ(guideAdjustedSpatialStep(0.2, 20, 8, 40, 0.05, 0.5), 0.2);
}

TEST(GuideSamplingUtils, ClampsToMinimum)
{
  EXPECT_DOUBLE_EQ(guideAdjustedSpatialStep(0.01, 20, 8, 40, 0.05, 0.5), 0.05);
}

TEST(GuideSamplingUtils, ClampsToMaximum)
{
  EXPECT_DOUBLE_EQ(guideAdjustedSpatialStep(10.0, 20, 8, 40, 0.05, 0.5), 0.5);
}

TEST(GuideSamplingUtils, OnePointStillReducesStep)
{
  EXPECT_LT(guideAdjustedSpatialStep(0.2, 1, 8, 40, 0.05, 0.5), 0.2);
}
