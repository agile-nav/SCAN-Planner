// 深度投影容量回归：大分辨率必须按实际图像扩容，不能再用固定 640x480。
#include <gtest/gtest.h>
#include <cstdint>
#include <plan_env/depth_projection_utils.h>

TEST(DepthProjectionCapacity, GrowsWithActualImageSize)
{
  const std::size_t legacy = 640u * 480u / 2u / 2u;
  EXPECT_GE(scan_planner::depthProjectionCapacity(640, 480, 2), legacy);
  EXPECT_GT(scan_planner::depthProjectionCapacity(848, 480, 2), legacy);
  EXPECT_GT(scan_planner::depthProjectionCapacity(1280, 720, 2), legacy);
}

TEST(DepthProjectionCapacity, InvalidInputsReturnZero)
{
  EXPECT_EQ(scan_planner::depthProjectionCapacity(0, 480, 2), 0u);
  EXPECT_EQ(scan_planner::depthProjectionCapacity(640, -1, 2), 0u);
  EXPECT_EQ(scan_planner::depthProjectionCapacity(640, 480, 0), 0u);
}

TEST(DepthPixelAction, ZeroDepthIsUnknownNotFree)
{
  using scan_planner::DepthPixelAction;
  EXPECT_EQ(scan_planner::classifyDepthPixel(0, 0.0, 0.1, 5.0), DepthPixelAction::IgnoreUnknown);
  // 真实回波小于近距阈值 → 也忽略
  EXPECT_EQ(scan_planner::classifyDepthPixel(1, 0.05, 0.1, 5.0), DepthPixelAction::IgnoreUnknown);
  // 超过远距阈值 → 按最大射程空闲处理
  EXPECT_EQ(scan_planner::classifyDepthPixel(600, 6.0, 0.1, 5.0), DepthPixelAction::FreeAtMaxRange);
  EXPECT_EQ(scan_planner::classifyDepthPixel(100, 1.0, 0.1, 5.0), DepthPixelAction::Measured);
}
