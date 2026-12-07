// 发布降采样纯函数的回归测试：
//   · stride 的边界与向上取整；
//   · 块质心；
//   · stride=1 / stride>1 两条路径；
//   · surface_only 只保留外皮；
//   · 高度过滤。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <plan_env/publish_downsample_utils.h>

namespace
{
bool inBox(int x, int y, int z, int nx, int ny, int nz)
{
  return x >= 0 && x < nx && y >= 0 && y < ny && z >= 0 && z < nz;
}
}  // namespace

TEST(PublishVoxelStride, DisabledOrInvalidKeepsOriginalResolution)
{
  EXPECT_EQ(scan_planner::publishVoxelStride(0.05, 0.0), 1);
  EXPECT_EQ(scan_planner::publishVoxelStride(0.05, -0.1), 1);
  EXPECT_EQ(scan_planner::publishVoxelStride(0.05, std::numeric_limits<double>::quiet_NaN()), 1);
  EXPECT_EQ(scan_planner::publishVoxelStride(0.0, 0.1), 1);
  EXPECT_EQ(scan_planner::publishVoxelStride(0.05, 0.05), 1);
  EXPECT_EQ(scan_planner::publishVoxelStride(0.05, 0.04), 1);
}

TEST(PublishVoxelStride, RoundsUpToWholeCells)
{
  EXPECT_EQ(scan_planner::publishVoxelStride(0.05, 0.10), 2);
  EXPECT_EQ(scan_planner::publishVoxelStride(0.05, 0.11), 3);
  EXPECT_EQ(scan_planner::publishVoxelStride(0.05, 0.15), 3);
  EXPECT_EQ(scan_planner::publishVoxelStride(0.05, 0.20), 4);
  EXPECT_EQ(scan_planner::publishVoxelStride(0.10, 0.15), 2);
}

TEST(PublishBlockCount, CeilDivision)
{
  EXPECT_EQ(scan_planner::publishBlockCount(200, 1), 200);
  EXPECT_EQ(scan_planner::publishBlockCount(200, 2), 100);
  EXPECT_EQ(scan_planner::publishBlockCount(200, 3), 67);
  EXPECT_EQ(scan_planner::publishBlockCount(201, 3), 67);
  EXPECT_EQ(scan_planner::publishBlockCount(0, 2), 0);
  EXPECT_EQ(scan_planner::publishBlockCount(200, 0), 0);
}

TEST(PublishBlockGrid, ComputesCentroidOfBlock)
{
  scan_planner::PublishBlockGrid grid;
  grid.reset(Eigen::Vector3i(0, 0, 0), Eigen::Vector3i(1, 1, 1), 2);
  EXPECT_EQ(grid.blocksX(), 1);
  EXPECT_EQ(grid.blocksY(), 1);
  EXPECT_EQ(grid.blocksZ(), 1);
  EXPECT_EQ(grid.allocatedBlocks(), 1u);

  grid.addCell(0, 0, 0, Eigen::Vector3d(0.5, 0.5, 0.5));
  grid.addCell(1, 1, 1, Eigen::Vector3d(1.5, 1.5, 1.5));

  Eigen::Vector3d center;
  ASSERT_TRUE(grid.centroid(0, 0, 0, center));
  EXPECT_NEAR(center.x(), 1.0, 1e-6);
  EXPECT_NEAR(center.y(), 1.0, 1e-6);
  EXPECT_NEAR(center.z(), 1.0, 1e-6);
}

TEST(PublishBlockGrid, EmptyOrOutOfRangeBlockHasNoCentroid)
{
  scan_planner::PublishBlockGrid grid;
  grid.reset(Eigen::Vector3i(0, 0, 0), Eigen::Vector3i(1, 1, 1), 2);

  Eigen::Vector3d center;
  EXPECT_FALSE(grid.centroid(0, 0, 0, center));
  EXPECT_FALSE(grid.centroid(1, 0, 0, center));

  // 越界加入不应崩溃，也不应产生点
  grid.addCell(-100, 0, 0, Eigen::Vector3d(-99.5, 0.5, 0.5));
  grid.addCell(100, 0, 0, Eigen::Vector3d(100.5, 0.5, 0.5));
  std::vector<Eigen::Vector3d> points;
  grid.appendCentroids(points);
  EXPECT_TRUE(points.empty());
}

TEST(CollectVoxelizedCloud, StrideOneKeepsEveryOccupiedCell)
{
  const auto occupied = [](int x, int y, int z) {
    return inBox(x, y, z, 2, 2, 2) && x == 0 && y == 0 && z == 0;
  };
  scan_planner::PublishBlockGrid grid;
  const auto points = scan_planner::collectVoxelizedCloud(
      Eigen::Vector3i(0, 0, 0), Eigen::Vector3i(1, 1, 1),
      1.0, 0.0, false, std::numeric_limits<double>::infinity(),
      occupied, grid);
  ASSERT_EQ(points.size(), 1u);
  EXPECT_NEAR(points[0].x(), 0.5, 1e-9);
  EXPECT_NEAR(points[0].y(), 0.5, 1e-9);
  EXPECT_NEAR(points[0].z(), 0.5, 1e-9);
}

TEST(CollectVoxelizedCloud, StrideTwoOutputsOneCentroidPerBlock)
{
  const auto occupied = [](int x, int y, int z) {
    return inBox(x, y, z, 2, 2, 2);
  };
  scan_planner::PublishBlockGrid grid;
  const auto points = scan_planner::collectVoxelizedCloud(
      Eigen::Vector3i(0, 0, 0), Eigen::Vector3i(1, 1, 1),
      1.0, 2.0, false, std::numeric_limits<double>::infinity(),
      occupied, grid);
  ASSERT_EQ(points.size(), 1u);
  EXPECT_NEAR(points[0].x(), 1.0, 1e-6);
  EXPECT_NEAR(points[0].y(), 1.0, 1e-6);
  EXPECT_NEAR(points[0].z(), 1.0, 1e-6);
}

TEST(CollectVoxelizedCloud, SurfaceOnlySkipsFullyEnclosedCell)
{
  const auto occupied = [](int x, int y, int z) {
    return inBox(x, y, z, 3, 3, 3);
  };
  scan_planner::PublishBlockGrid grid;
  const auto points = scan_planner::collectVoxelizedCloud(
      Eigen::Vector3i(0, 0, 0), Eigen::Vector3i(2, 2, 2),
      1.0, 0.0, true, std::numeric_limits<double>::infinity(),
      occupied, grid);

  // 3x3x3 实心立方体：只跳过正中心一格，剩余 26 格都是外皮。
  ASSERT_EQ(points.size(), 26u);
  for (const auto &p : points)
    EXPECT_FALSE(std::abs(p.x() - 1.5) < 1e-9 &&
                 std::abs(p.y() - 1.5) < 1e-9 &&
                 std::abs(p.z() - 1.5) < 1e-9);
}

TEST(CollectVoxelizedCloud, HeightFilterDropsPointsAboveLimit)
{
  const auto occupied = [](int x, int y, int z) {
    return inBox(x, y, z, 2, 2, 2);
  };
  scan_planner::PublishBlockGrid grid;
  const auto points = scan_planner::collectVoxelizedCloud(
      Eigen::Vector3i(0, 0, 0), Eigen::Vector3i(1, 1, 1),
      1.0, 0.0, false, 0.75,
      occupied, grid);
  ASSERT_EQ(points.size(), 4u);  // 只保留 z=0.5 的一层
  for (const auto &p : points)
    EXPECT_NEAR(p.z(), 0.5, 1e-9);
}
