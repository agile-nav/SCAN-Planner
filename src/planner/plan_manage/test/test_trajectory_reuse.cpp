// ============================================================================
// 文件：test/test_trajectory_reuse.cpp
//
// 【测什么】
//   include/plan_manage/trajectory_reuse_utils.h 的 canReusePreviousTrajectory：
//   只有“轨迹有效且当前时刻还没走到末尾”才允许 Case B 复用上一条轨迹。
//
// 【为什么需要】
//   轨迹走完后 Case B 会得到空 segment_point，旧实现会下标 -1 或无限缩小
//   cps_dist；这个测试锁住修复后的闸门边界。
// ============================================================================
#include <gtest/gtest.h>
#include <plan_manage/trajectory_reuse_utils.h>

using scan_planner::canReusePreviousTrajectory;

TEST(TrajectoryReuse, ReusesOnlyWhileSegmentRemains)
{
  EXPECT_TRUE(canReusePreviousTrajectory(0.0, 5.0));
  EXPECT_TRUE(canReusePreviousTrajectory(2.5, 5.0));
  EXPECT_TRUE(canReusePreviousTrajectory(4.998, 5.0));
}

TEST(TrajectoryReuse, RejectsExhaustedOrInvalidTrajectory)
{
  // 已经走到末尾/超过末尾：Case B 的采样循环会得到空 segment_point。
  EXPECT_FALSE(canReusePreviousTrajectory(5.0, 5.0));
  EXPECT_FALSE(canReusePreviousTrajectory(5.1, 5.0));
  EXPECT_FALSE(canReusePreviousTrajectory(4.9995, 5.0));
  // 没有轨迹/时钟回退/非有限值。
  EXPECT_FALSE(canReusePreviousTrajectory(0.0, 0.0));
  EXPECT_FALSE(canReusePreviousTrajectory(-0.1, 5.0));
  EXPECT_FALSE(canReusePreviousTrajectory(std::nan(""), 5.0));
  EXPECT_FALSE(canReusePreviousTrajectory(1.0, std::nan("")));
}
