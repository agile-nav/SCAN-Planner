// FOV 数学回归：布尔表达式误写进 acos 会让边界判断变成 0/1 弧度。
#include <gtest/gtest.h>
#include <fov_utils.h>

TEST(FovUtils, UsesAngleNotBooleanComparison)
{
  const Eigen::Vector3d axis(1.0, 0.0, 0.0);
  const double half = M_PI / 4.0;  // 45 度
  EXPECT_TRUE(scan_planner::withinVerticalFov(Eigen::Vector3d(1.0, 0.0, 0.0), axis, half));
  EXPECT_TRUE(scan_planner::withinVerticalFov(Eigen::Vector3d(1.0, 0.5, 0.0), axis, half));
  EXPECT_FALSE(scan_planner::withinVerticalFov(Eigen::Vector3d(0.0, 1.0, 0.0), axis, half));
  // 零长度方向/轴不崩溃；方向退化时放行。
  EXPECT_TRUE(scan_planner::withinVerticalFov(Eigen::Vector3d::Zero(), axis, half));
  EXPECT_TRUE(scan_planner::withinVerticalFov(Eigen::Vector3d(1.0, 0.0, 0.0),
                                              Eigen::Vector3d::Zero(), half));
}
