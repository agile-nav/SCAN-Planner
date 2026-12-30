#include <gtest/gtest.h>

#include "plan_manage/local_target_utils.h"

namespace
{
using scan_planner::AcceptFn;
using scan_planner::FallbackLimits;
using scan_planner::PositionFn;
using scan_planner::clampLocalHorizon;
using scan_planner::closeToGoal2D;
using scan_planner::findFallbackTarget;
using scan_planner::findForwardTarget;
using scan_planner::projectOntoPath;
using scan_planner::setStartHeightFromReferencePathXY;
using scan_planner::targetFarEnough;

PositionFn linePath(const Eigen::Vector3d &start = Eigen::Vector3d::Zero(),
                    const Eigen::Vector3d &direction = Eigen::Vector3d::UnitY(),
                    double speed = 1.0)
{
  // 先把方向单位化再捕获，避免 Eigen 惰性表达式引用临时量。
  const Eigen::Vector3d unit = direction.normalized();
  return [start, unit, speed](double t) {
    return start + unit * speed * t;
  };
}

TEST(LocalTargetUtils, ClampsHorizonToLocalMap)
{
  EXPECT_NEAR(clampLocalHorizon(7.5, 5.0, 5.0, 0.25), 4.75, 1e-9);
  EXPECT_NEAR(clampLocalHorizon(7.5, 6.0, 6.0, 0.25), 5.75, 1e-9);
  EXPECT_NEAR(clampLocalHorizon(3.0, 5.0, 5.0, 0.25), 3.0, 1e-9);
}

TEST(LocalTargetUtils, ProjectsOntoNearestPathPoint)
{
  const auto path = linePath();
  const auto projection = projectOntoPath(path, 10.0, 0.05,
                                          Eigen::Vector3d(0.0, 3.0, 0.0));
  EXPECT_NEAR(projection.t_proj, 3.0, 0.06);
  EXPECT_NEAR(projection.min_dist, 0.0, 0.06);
}

TEST(LocalTargetUtils, PlanarProjectionIgnoresZ)
{
  // 参考路径悬在 z=5m；机器人 z=0m。平面投影只看 XY，落到 y=3m；
  // 3D 投影会保留 5m 的高度差，用于区分普通路径匹配与参考高度匹配。
  const auto path = linePath(Eigen::Vector3d(0.0, 0.0, 5.0), Eigen::Vector3d::UnitY(), 1.0);
  const Eigen::Vector3d start(0.0, 3.0, 0.0);

  const auto planar = projectOntoPath(path, 10.0, 0.05, start, true);
  EXPECT_NEAR(planar.t_proj, 3.0, 0.06);
  EXPECT_NEAR(planar.min_dist, 0.0, 0.06);

  const auto spatial = projectOntoPath(path, 10.0, 0.05, start, false);
  EXPECT_NEAR(spatial.t_proj, 3.0, 0.06);
  EXPECT_NEAR(spatial.min_dist, 5.0, 0.06);
}

TEST(LocalTargetUtils, StartHeightComesFromReferencePathXY)
{
  const auto path = linePath(Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::UnitY(), 1.0);
  Eigen::Vector3d start(0.25, 3.0, -0.2);

  ASSERT_TRUE(setStartHeightFromReferencePathXY(path, 10.0, 0.05, start));
  // XY 是机器人真实位置，必须保留；z 取参考路径在 y≈3m 处的高度 1.0。
  EXPECT_NEAR(start.x(), 0.25, 1e-12);
  EXPECT_NEAR(start.y(), 3.0, 1e-12);
  EXPECT_NEAR(start.z(), 1.0, 0.06);
}

TEST(LocalTargetUtils, ForwardTargetUsesArcLength)
{
  const auto path = linePath();
  const auto result = findForwardTarget(path, 10.0, 0.0, 4.5, 0.05,
                                        Eigen::Vector3d(0.0, 10.0, 0.0));
  ASSERT_TRUE(result.found);
  EXPECT_NEAR(result.t, 4.5, 0.06);
  EXPECT_NEAR(result.point.y(), 4.5, 0.06);
}

TEST(LocalTargetUtils, ForwardTargetFallsBackToEnd)
{
  const auto path = linePath();
  const auto end = Eigen::Vector3d(0.0, 10.0, 0.0);
  const auto too_far = findForwardTarget(path, 10.0, 0.0, 20.0, 0.05, end);
  EXPECT_FALSE(too_far.found);
  EXPECT_NEAR(too_far.t, 10.0, 1e-9);
  EXPECT_EQ(too_far.point, end);

  const auto near_end = findForwardTarget(path, 10.0, 8.0, 4.5, 0.05, end);
  EXPECT_FALSE(near_end.found);
  EXPECT_NEAR(near_end.t, 10.0, 1e-9);
}

TEST(LocalTargetUtils, FallbackRejectsTooClosePointExceptGoal)
{
  const Eigen::Vector3d start(0.0, 0.0, 0.0);
  EXPECT_FALSE(targetFarEnough(Eigen::Vector3d(0.0, 0.2, 0.0), 1.0, 10.0,
                               start, 0.4));
  EXPECT_TRUE(targetFarEnough(Eigen::Vector3d(0.0, 0.5, 0.0), 1.0, 10.0,
                              start, 0.4));
  // 全局终点即使很近也允许
  EXPECT_TRUE(targetFarEnough(Eigen::Vector3d(0.0, 0.2, 0.0), 10.0, 10.0,
                              start, 0.4));
}

TEST(LocalTargetUtils, CloseToGoalUsesPlanarDistanceAndPoint1Threshold)
{
  const Eigen::Vector3d start(1.0, 1.0, 0.5);
  // XY 距离 0.09m，即使 z 相差很大，也属于 close_to_goal（2D 判定）
  EXPECT_TRUE(closeToGoal2D(start, Eigen::Vector3d(1.09, 1.0, 10.0)));
  // XY 距离约 0.071m < 0.1m
  EXPECT_TRUE(closeToGoal2D(start, Eigen::Vector3d(1.05, 1.05, 0.5)));
  // XY 距离约 0.141m > 0.1m
  EXPECT_FALSE(closeToGoal2D(start, Eigen::Vector3d(1.1, 1.1, 0.5)));
  // XY 距离约 0.156m > 0.1m
  EXPECT_FALSE(closeToGoal2D(start, Eigen::Vector3d(1.12, 1.1, 0.5)));
}

TEST(LocalTargetUtils, FallbackSearchesForwardThenBackward)
{
  const auto path = linePath();
  const auto end = Eigen::Vector3d(0.0, 10.0, 0.0);

  AcceptFn forward = [](const Eigen::Vector3d &, double t) {
    return t > 6.0 && t < 6.2;
  };
  const auto f = findFallbackTarget(path, 10.0, 0.0, 5.0, 0.1, forward, end);
  ASSERT_TRUE(f.found);
  EXPECT_GT(f.t, 6.0);
  EXPECT_LT(f.t, 6.2);

  AcceptFn backward = [](const Eigen::Vector3d &, double t) {
    return t > 4.0 && t < 4.5;
  };
  const auto b = findFallbackTarget(path, 10.0, 0.0, 5.0, 0.1, backward, end);
  ASSERT_TRUE(b.found);
  EXPECT_GT(b.t, 4.0);
  EXPECT_LT(b.t, 4.5);
}

TEST(LocalTargetUtils, FallbackReportsNoFreeTarget)
{
  const auto path = linePath();
  const auto end = Eigen::Vector3d(0.0, 10.0, 0.0);
  AcceptFn none = [](const Eigen::Vector3d &, double) { return false; };
  const auto result = findFallbackTarget(path, 10.0, 0.0, 5.0, 0.1, none, end);
  EXPECT_FALSE(result.found);
}

TEST(LocalTargetUtils, FallbackAllowsCloseGlobalGoal)
{
  const auto path = linePath();
  const auto end = Eigen::Vector3d(0.0, 10.0, 0.0);
  const Eigen::Vector3d start(0.0, 9.8, 0.0);
  AcceptFn end_only = [&](const Eigen::Vector3d &pt, double t) {
    return t >= 10.0 - 1e-3 &&
           scan_planner::targetFarEnough(pt, t, 10.0, start, 0.4);
  };
  const auto result = findFallbackTarget(path, 10.0, 0.0, 9.9, 0.1, end_only, end);
  ASSERT_TRUE(result.found);
  EXPECT_NEAR(result.t, 10.0, 1e-9);
}

// A2：只允许在原目标附近的弧长窗口内搜索，不能跳到 3m 外的自由点。
TEST(LocalTargetUtils, FallbackRejectsPointBeyondArcWindow)
{
  const auto path = linePath();
  const auto end = Eigen::Vector3d(0.0, 10.0, 0.0);
  AcceptFn far = [](const Eigen::Vector3d &, double t) { return t > 8.0; };
  FallbackLimits limits;
  limits.max_arc_distance = 1.5;
  limits.max_z_span = 0.0;
  limits.max_z_step = 0.0;
  const auto result = findFallbackTarget(path, 10.0, 0.0, 5.0, 0.1, far, end, limits);
  EXPECT_FALSE(result.found);
}

// A3：原目标与候选点之间出现整层 z 跳变时，不能跨过去选点。
TEST(LocalTargetUtils, FallbackRejectsPathWithZStep)
{
  PositionFn stepped = [](double t) {
    return Eigen::Vector3d(0.0, t, t < 5.1 ? 0.0 : 1.0);
  };
  const auto end = Eigen::Vector3d(0.0, 10.0, 1.0);
  AcceptFn after_step = [](const Eigen::Vector3d &, double t) {
    return t > 5.2 && t < 5.4;
  };
  FallbackLimits limits;
  limits.max_arc_distance = 1.5;
  limits.max_z_span = 0.8;
  limits.max_z_step = 0.30;
  const auto result = findFallbackTarget(stepped, 10.0, 0.0, 5.0, 0.1, after_step, end, limits);
  EXPECT_FALSE(result.found) << "跨过 z 跳变的候选点不应被接受";
}

// A3：正常的连续坡道允许 z 变化，不能被 z 检查误杀。
TEST(LocalTargetUtils, FallbackAllowsContinuousZRamp)
{
  PositionFn ramp = [](double t) { return Eigen::Vector3d(0.0, t, 0.2 * t); };
  const auto end = Eigen::Vector3d(0.0, 10.0, 2.0);
  AcceptFn near = [](const Eigen::Vector3d &, double t) {
    return t > 5.9 && t < 6.1;
  };
  FallbackLimits limits;
  limits.max_arc_distance = 1.5;
  limits.max_z_span = 0.8;
  limits.max_z_step = 0.30;
  const auto result = findFallbackTarget(ramp, 10.0, 0.0, 5.0, 0.1, near, end, limits);
  ASSERT_TRUE(result.found);
  EXPECT_NEAR(result.t, 6.0, 0.11);
}

// A4：窗口内前后都有候选时，选离原目标更近的那个，而不是“前方第一个”。
TEST(LocalTargetUtils, FallbackChoosesNearestCandidate)
{
  const auto path = linePath();
  const auto end = Eigen::Vector3d(0.0, 10.0, 0.0);
  AcceptFn both = [](const Eigen::Vector3d &, double t) {
    return (t > 5.9 && t < 6.1) || (t > 4.4 && t < 4.6);
  };
  FallbackLimits limits;
  limits.max_arc_distance = 1.5;
  limits.max_z_span = 0.0;
  limits.max_z_step = 0.0;
  const auto result = findFallbackTarget(path, 10.0, 0.0, 5.0, 0.1, both, end, limits);
  ASSERT_TRUE(result.found);
  EXPECT_NEAR(result.t, 4.5, 0.11) << "0.5m 的后方候选应优先于 1.0m 的前方候选";
}

// A2/A3 组合：z 差超过 span 的候选即使弧长在窗口内也应被拒绝。
TEST(LocalTargetUtils, FallbackRejectsCandidateBeyondZSpan)
{
  PositionFn ramp = [](double t) { return Eigen::Vector3d(0.0, t, 0.6 * t); };
  const auto end = Eigen::Vector3d(0.0, 10.0, 6.0);
  AcceptFn far = [](const Eigen::Vector3d &, double t) { return t > 6.4 && t < 6.6; };
  FallbackLimits limits;
  limits.max_arc_distance = 1.5;
  limits.max_z_span = 0.8;
  limits.max_z_step = 0.30;
  const auto result = findFallbackTarget(ramp, 10.0, 0.0, 5.0, 0.1, far, end, limits);
  EXPECT_FALSE(result.found);
}
}  // namespace
