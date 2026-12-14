// ============================================================================
// 文件：test/test_reference_path_utils.cpp
//
// 【测什么】
//   include/plan_manage/reference_path_utils.h 里两个纯函数的行为：
//     prepareReferenceWaypoints  路径 → 航点（抽稀、抬高、合法性校验）
//     transformReferencePath     路径整体做坐标系变换
//
// 【怎么跑】
//   colcon test --packages-select scan_planner --ctest-args -R reference
// ============================================================================
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include <plan_manage/reference_path_utils.h>

namespace
{

// 小工具：造一个只有位置的 PoseStamped
geometry_msgs::msg::PoseStamped pose(double x, double y, double z)
{
  geometry_msgs::msg::PoseStamped result;
  result.pose.position.x = x;
  result.pose.position.y = y;
  result.pose.position.z = z;
  result.pose.orientation.w = 1.0;
  return result;
}

// 空路径、只有一个点的路径都必须被拒绝（否则构不成参考路径）
TEST(ReferencePathUtils, RejectsEmptyAndSinglePointPaths)
{
  std::vector<Eigen::Vector3d> waypoints;
  std::string error;
  nav_msgs::msg::Path path;
  EXPECT_FALSE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints, &error));
  EXPECT_TRUE(waypoints.empty());

  path.poses.push_back(pose(0.0, 0.0, 0.0));
  EXPECT_FALSE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints, &error));
  EXPECT_TRUE(waypoints.empty());
}

// 抽稀：间距小于 min_distance 的点被丢掉，但最后一个点必须保留；
// 同时验证高度被统一抬高了 body_height
TEST(ReferencePathUtils, DownsamplesInThreeDimensionsAndPreservesFinalPoint)
{
  nav_msgs::msg::Path path;
  path.poses = {
      pose(0.0, 0.0, 0.1),
      pose(0.0, 0.0, 0.1),
      pose(0.2, 0.0, 0.1),
      pose(0.4, 0.0, 0.1),
      pose(0.6, 0.0, 0.1),
      pose(0.7, 0.0, 0.1),
  };

  std::vector<Eigen::Vector3d> waypoints;
  ASSERT_TRUE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints));
  ASSERT_EQ(waypoints.size(), 3u);
  EXPECT_NEAR(waypoints.front().z(), 0.5, 1e-9);
  EXPECT_NEAR(waypoints[1].x(), 0.6, 1e-9);
  EXPECT_NEAR(waypoints.back().x(), 0.7, 1e-9);
  EXPECT_NEAR(waypoints.back().z(), 0.5, 1e-9);

  // 只有“原地升高”的两个点：不能因为水平方向没动就被抽成 1 个点
  path.poses = {pose(1.0, 2.0, 0.0), pose(1.0, 2.0, 0.6)};
  ASSERT_TRUE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints));
  ASSERT_EQ(waypoints.size(), 2u);
  EXPECT_NEAR(waypoints.back().z(), 1.0, 1e-9);
}

// 坐标里出现 NaN → 整条路径作废（否则会把优化器算崩）
TEST(ReferencePathUtils, RejectsNonFiniteCoordinates)
{
  nav_msgs::msg::Path path;
  path.poses = {
      pose(0.0, 0.0, 0.0),
      pose(std::numeric_limits<double>::quiet_NaN(), 1.0, 0.0),
  };

  std::vector<Eigen::Vector3d> waypoints;
  EXPECT_FALSE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints));
  EXPECT_TRUE(waypoints.empty());
}

// 坐标系变换：map 系下的路径 + “world ← map”的平移，应对应得到平移后的 world 坐标
TEST(ReferencePathUtils, TransformsPathIntoPlanningFrame)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  path.poses = {pose(1.0, 2.0, 0.5), pose(2.0, 2.0, 0.5)};
  for (auto &path_pose : path.poses)
    path_pose.header.frame_id = "map";

  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "world";
  transform.child_frame_id = "map";
  transform.transform.translation.x = 10.0;
  transform.transform.translation.y = -1.0;
  transform.transform.rotation.w = 1.0;

  nav_msgs::msg::Path transformed;
  std::string error;
  ASSERT_TRUE(scan_planner::transformReferencePath(path, transform, transformed, &error)) << error;
  ASSERT_EQ(transformed.poses.size(), 2u);
  EXPECT_EQ(transformed.header.frame_id, "world");
  EXPECT_EQ(transformed.poses[0].header.frame_id, "world");
  EXPECT_NEAR(transformed.poses[0].pose.position.x, 11.0, 1e-9);
  EXPECT_NEAR(transformed.poses[0].pose.position.y, 1.0, 1e-9);
  EXPECT_NEAR(transformed.poses[0].pose.position.z, 0.5, 1e-9);
}

// 单点坐标系与整条路径不一致 → 拒绝（避免结果错位）
TEST(ReferencePathUtils, RejectsMixedPoseFrames)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  path.poses = {pose(0.0, 0.0, 0.0), pose(1.0, 0.0, 0.0)};
  path.poses[1].header.frame_id = "odom";

  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "world";
  transform.child_frame_id = "map";
  transform.transform.rotation.w = 1.0;

  nav_msgs::msg::Path transformed;
  std::string error;
  EXPECT_FALSE(scan_planner::transformReferencePath(path, transform, transformed, &error));
  EXPECT_TRUE(transformed.poses.empty());
}


// 原始点到“输出折线”的最大 3D 偏差；用于验证抽稀没有把形状切掉。
double maxDeviationToPolyline(const std::vector<Eigen::Vector3d> &raw,
                              const std::vector<Eigen::Vector3d> &polyline)
{
  double max_deviation = 0.0;
  for (const auto &point : raw)
  {
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 1 < polyline.size(); ++i)
      best = std::min(best, scan_planner::pointToSegmentDistance3D(
                                point, polyline[i], polyline[i + 1]));
    max_deviation = std::max(max_deviation, best);
  }
  return max_deviation;
}

std::vector<Eigen::Vector3d> makeStraightPath(std::size_t count, double step)
{
  std::vector<Eigen::Vector3d> points;
  points.reserve(count);
  for (std::size_t i = 0; i < count; ++i)
    points.emplace_back(step * static_cast<double>(i), 0.0, 0.5);
  return points;
}


// 全局参考路径预算抽稀：短路径必须逐点不变，关闭开关也必须逐点不变。
TEST(ReferencePathResample, KeepsShortPathAndDisabledSwitch)
{
  std::vector<Eigen::Vector3d> input;
  for (int i = 0; i < 20; ++i)
    input.emplace_back(0.5 * i, 0.2 * std::sin(0.3 * i), 0.5);

  std::vector<Eigen::Vector3d> output;
  double used_tolerance = -1.0;
  ASSERT_TRUE(scan_planner::resampleGlobalReferenceWaypoints(
      input, 80, 40, 0.25, output, &used_tolerance));
  ASSERT_EQ(output.size(), input.size());
  for (std::size_t i = 0; i < input.size(); ++i)
    EXPECT_LT((output[i] - input[i]).norm(), 1e-12);
  EXPECT_DOUBLE_EQ(used_tolerance, 0.0);

  output.clear();
  ASSERT_TRUE(scan_planner::resampleGlobalReferenceWaypoints(
      input, 0, 40, 0.25, output));
  ASSERT_EQ(output.size(), input.size());
  for (std::size_t i = 0; i < input.size(); ++i)
    EXPECT_LT((output[i] - input[i]).norm(), 1e-12);
}

// 稠密直线：点数必须压到预算内，首尾不变，且至少保留 min_segments 段。
TEST(ReferencePathResample, CapsDenseStraightPathAndKeepsSegments)
{
  const auto input = makeStraightPath(1001, 0.1);  // 100 m
  std::vector<Eigen::Vector3d> output;
  double used_tolerance = 0.0;
  ASSERT_TRUE(scan_planner::resampleGlobalReferenceWaypoints(
      input, 80, 40, 0.25, output, &used_tolerance));

  EXPECT_LE(output.size(), 80u);
  EXPECT_GE(output.size(), 41u);  // min_segments + 1
  EXPECT_GE(output.size() - 1, 40u);
  EXPECT_LT((output.front() - input.front()).norm(), 1e-12);
  EXPECT_LT((output.back() - input.back()).norm(), 1e-12);
  EXPECT_LT(maxDeviationToPolyline(input, output), 1e-9);
}

// 90° 拐角：抽稀后必须保留拐角附近的点，不能把墙角切掉。
TEST(ReferencePathResample, PreservesCorner)
{
  std::vector<Eigen::Vector3d> input;
  for (int i = 0; i <= 100; ++i)
    input.emplace_back(0.1 * i, 0.0, 0.5);
  for (int i = 1; i <= 100; ++i)
    input.emplace_back(10.0, 0.1 * i, 0.5);
  const Eigen::Vector3d corner(10.0, 0.0, 0.5);

  std::vector<Eigen::Vector3d> output;
  ASSERT_TRUE(scan_planner::resampleGlobalReferenceWaypoints(
      input, 40, 20, 0.10, output));

  EXPECT_LE(output.size(), 40u);
  double nearest_corner = std::numeric_limits<double>::infinity();
  for (const auto &point : output)
    nearest_corner = std::min(nearest_corner, (point - corner).norm());
  EXPECT_LT(nearest_corner, 0.30);
  EXPECT_LT(maxDeviationToPolyline(input, output), 0.10 + 1e-6);
}

// 楼梯 z：3D DP 必须保留台阶高度变化，不能把 z 抹平。
TEST(ReferencePathResample, PreservesStairHeight)
{
  std::vector<Eigen::Vector3d> input;
  for (int i = 0; i <= 200; ++i)
  {
    const double x = 0.1 * i;
    const double z = 0.2 * std::floor(x / 2.0);
    input.emplace_back(x, 0.0, z);
  }

  std::vector<Eigen::Vector3d> output;
  ASSERT_TRUE(scan_planner::resampleGlobalReferenceWaypoints(
      input, 80, 20, 0.10, output));

  EXPECT_LE(output.size(), 80u);
  EXPECT_LT(maxDeviationToPolyline(input, output), 0.10 + 1e-6);
  // 输出不能退化成一条常 z 的直线。
  double zmin = std::numeric_limits<double>::infinity();
  double zmax = -std::numeric_limits<double>::infinity();
  for (const auto &point : output)
  {
    zmin = std::min(zmin, point.z());
    zmax = std::max(zmax, point.z());
  }
  EXPECT_GT(zmax - zmin, 1.0);
}

// 极小预算：DP 仍超预算时必须走等弧长兜底，且绝不超点数。
TEST(ReferencePathResample, FallsBackToUniformBudget)
{
  std::vector<Eigen::Vector3d> input;
  for (int i = 0; i < 1000; ++i)
    input.emplace_back(0.1 * i, 0.4 * std::sin(0.7 * i), 0.5);

  std::vector<Eigen::Vector3d> output;
  ASSERT_TRUE(scan_planner::resampleGlobalReferenceWaypoints(
      input, 10, 9, 0.01, output));

  EXPECT_LE(output.size(), 10u);
  EXPECT_GE(output.size(), 2u);
  EXPECT_LT((output.front() - input.front()).norm(), 1e-12);
  EXPECT_LT((output.back() - input.back()).norm(), 1e-12);
}

// 非法/退化输入必须失败，不能把 NaN 传给 minSnapTraj。
TEST(ReferencePathResample, RejectsNonFiniteAndDegenerate)
{
  std::vector<Eigen::Vector3d> output;

  std::vector<Eigen::Vector3d> bad = makeStraightPath(100, 0.1);
  bad[50].x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(scan_planner::resampleGlobalReferenceWaypoints(
      bad, 40, 20, 0.25, output));
  EXPECT_TRUE(output.empty());

  std::vector<Eigen::Vector3d> degenerate(100, Eigen::Vector3d(1.0, 2.0, 0.5));
  EXPECT_FALSE(scan_planner::resampleGlobalReferenceWaypoints(
      degenerate, 40, 20, 0.25, output));
  EXPECT_TRUE(output.empty());
}

}  // namespace
