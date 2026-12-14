// ============================================================================
// 文件：test/test_spline_traj.cpp
//
// 插值型三次样条的契约测试：
//   · 严格过每个输入点；
//   · 节点处速度连续（这是“几何样条 + 分段时间”最容易踩的坑）；
//   · 首尾 0.5v 斜坡、时间 clamp、退化输入；
//   · 直线/圆弧/台阶三类几何；
//   · GlobalTrajectory 封装的运行时选择。
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Eigen>

#include <traj_utils/global_trajectory.h>
#include <traj_utils/spline_traj.h>

namespace
{
using scan_planner::GlobalTrajectory;
using scan_planner::SplineTraj;

std::vector<Eigen::Vector3d> makeStraight(double length, double spacing)
{
  std::vector<Eigen::Vector3d> pts;
  const int n = static_cast<int>(std::floor(length / spacing)) + 1;
  for (int i = 0; i < n; ++i)
    pts.push_back(Eigen::Vector3d(spacing * i, 0.0, 0.0));
  if ((pts.back() - Eigen::Vector3d(length, 0.0, 0.0)).norm() > 1e-9)
    pts.push_back(Eigen::Vector3d(length, 0.0, 0.0));
  return pts;
}

std::vector<Eigen::Vector3d> makeArc(double radius, double spacing)
{
  std::vector<Eigen::Vector3d> pts;
  const double total = 0.5 * M_PI * radius;
  const int n = static_cast<int>(std::ceil(total / spacing)) + 1;
  for (int i = 0; i < n; ++i)
  {
    const double th = 0.5 * M_PI * static_cast<double>(i) / (n - 1);
    pts.push_back(Eigen::Vector3d(radius * std::sin(th), radius - radius * std::cos(th), 0.0));
  }
  return pts;
}
}  // namespace

TEST(SplineTraj, InterpolatesEveryInputPoint)
{
  SplineTraj traj;
  const auto pts = makeStraight(10.0, 0.5);
  ASSERT_TRUE(traj.build(pts, 1.0, 1.0));
  ASSERT_EQ(traj.knotTimes().size(), pts.size());

  double max_err = 0.0;
  for (std::size_t i = 0; i < pts.size(); ++i)
    max_err = std::max(max_err, (traj.evaluate(traj.knotTimes()[i]) - pts[i]).norm());
  EXPECT_LT(max_err, 1e-9);
}

TEST(SplineTraj, VelocityIsContinuousAtKnots)
{
  SplineTraj traj;
  const auto pts = makeStraight(10.0, 0.5);
  ASSERT_TRUE(traj.build(pts, 1.0, 1.0));

  double max_jump = 0.0;
  for (std::size_t k = 1; k + 1 < traj.knotTimes().size(); ++k)
  {
    const double t = traj.knotTimes()[k];
    const double jump = (traj.evaluateVel(t - 1e-6) - traj.evaluateVel(t + 1e-6)).norm();
    max_jump = std::max(max_jump, jump);
  }
  // 分段时间造成的速度跳变通常是 0.5 m/s 量级，这里必须远小于它。
  EXPECT_LT(max_jump, 1e-2);
}

TEST(SplineTraj, RampSlowsBothEnds)
{
  SplineTraj traj;
  const auto pts = makeStraight(10.0, 0.5);
  ASSERT_TRUE(traj.build(pts, 1.0, 1.0));

  const double v_start = traj.evaluateVel(0.0).norm();
  const double v_mid = traj.evaluateVel(0.5 * traj.getTimeSum()).norm();
  EXPECT_NEAR(v_start, 0.5, 0.05);
  EXPECT_NEAR(v_mid, 1.0, 0.05);
  EXPECT_GT(traj.getTimeSum(), 10.0);  // 斜坡 + 总长/名义速度
}

TEST(SplineTraj, DegenerateInputsReturnEmpty)
{
  SplineTraj traj;
  EXPECT_FALSE(traj.build({}, 1.0, 1.0));
  EXPECT_TRUE(traj.empty());
  EXPECT_EQ(traj.getTimeSum(), 0.0);

  EXPECT_FALSE(traj.build({Eigen::Vector3d::Zero()}, 1.0, 1.0));
  EXPECT_TRUE(traj.empty());

  const std::vector<Eigen::Vector3d> duplicates(5, Eigen::Vector3d(1.0, 2.0, 3.0));
  EXPECT_FALSE(traj.build(duplicates, 1.0, 1.0));
  EXPECT_TRUE(traj.empty());

  std::vector<Eigen::Vector3d> bad = {Eigen::Vector3d::Zero(),
                                      Eigen::Vector3d(std::nan(""), 0.0, 0.0)};
  EXPECT_FALSE(traj.build(bad, 1.0, 1.0));

  const auto pts = makeStraight(2.0, 0.5);
  EXPECT_FALSE(traj.build(pts, 0.0, 1.0));   // 名义速度为 0
  EXPECT_TRUE(traj.empty());
}

TEST(SplineTraj, StraightLineHasNoChordDeviation)
{
  SplineTraj traj;
  ASSERT_TRUE(traj.build(makeStraight(5.0, 0.25), 1.0, 0.5));
  EXPECT_LT(traj.maxChordDeviation(), 1e-9);
}

TEST(SplineTraj, ArcStaysCloseToPolyline)
{
  SplineTraj traj;
  ASSERT_TRUE(traj.build(makeArc(10.0, 0.2), 1.0, 1.0));
  // 0.2 m 点距、R=10 的圆弧，弦高约 0.5 mm；插值曲线应同一量级。
  EXPECT_LT(traj.maxChordDeviation(), 0.01);
}

TEST(SplineTraj, StairStepOvershootIsBounded)
{
  std::vector<Eigen::Vector3d> pts;
  const double z[] = {0.0, 0.0, 0.0, 0.15, 0.15, 0.15};
  for (int i = 0; i < 6; ++i)
    pts.push_back(Eigen::Vector3d(0.4 * i, 0.0, z[i]));

  SplineTraj traj;
  ASSERT_TRUE(traj.build(pts, 1.0, 1.0));

  double zmin = 1e9, zmax = -1e9;
  const int samples = 2000;
  for (int i = 0; i <= samples; ++i)
  {
    const double t = traj.getTimeSum() * i / samples;
    const double zz = traj.evaluate(t).z();
    zmin = std::min(zmin, zz);
    zmax = std::max(zmax, zz);
  }
  EXPECT_LT(zmax - 0.15, 0.03);
  EXPECT_LT(0.0 - zmin, 0.03);
}

TEST(SplineTraj, TimeIsClampedAtBothEnds)
{
  SplineTraj traj;
  const auto pts = makeArc(3.0, 0.4);
  ASSERT_TRUE(traj.build(pts, 1.0, 0.5));

  EXPECT_LT((traj.evaluate(-1.0) - pts.front()).norm(), 1e-9);
  EXPECT_LT((traj.evaluate(traj.getTimeSum() + 1.0) - pts.back()).norm(), 1e-9);
}

TEST(SplineTraj, TwoPointPathIsLinear)
{
  std::vector<Eigen::Vector3d> pts = {Eigen::Vector3d(0.0, 0.0, 0.0),
                                      Eigen::Vector3d(3.0, 0.0, 0.0)};
  SplineTraj traj;
  ASSERT_TRUE(traj.build(pts, 1.0, 0.0));
  EXPECT_GT(traj.getTimeSum(), 0.0);

  const Eigen::Vector3d mid = traj.evaluate(0.5 * traj.getTimeSum());
  EXPECT_NEAR(mid.x(), 1.5, 1e-9);
  EXPECT_NEAR(mid.y(), 0.0, 1e-12);
}

TEST(SplineTraj, AccelerationIsFinite)
{
  SplineTraj traj;
  ASSERT_TRUE(traj.build(makeArc(5.0, 0.3), 1.0, 0.5));
  for (int i = 0; i <= 500; ++i)
  {
    const double t = traj.getTimeSum() * i / 500.0;
    EXPECT_TRUE(traj.evaluateAcc(t).allFinite());
    EXPECT_TRUE(traj.evaluateVel(t).allFinite());
  }
}

TEST(GlobalTrajectory, SelectsImplementationAtRuntime)
{
  GlobalTrajectory::Type parsed;
  EXPECT_TRUE(GlobalTrajectory::typeFromString("polynomial", &parsed));
  EXPECT_EQ(parsed, GlobalTrajectory::Type::kPolynomial);
  EXPECT_TRUE(GlobalTrajectory::typeFromString("spline", &parsed));
  EXPECT_EQ(parsed, GlobalTrajectory::Type::kSpline);
  EXPECT_FALSE(GlobalTrajectory::typeFromString("bogus", &parsed));

  GlobalTrajectory traj;
  ASSERT_TRUE(traj.buildSpline(makeStraight(4.0, 0.5), 1.0, 0.5));
  EXPECT_EQ(traj.type(), GlobalTrajectory::Type::kSpline);
  EXPECT_GT(traj.getTimeSum(), 0.0);

  Eigen::MatrixXd pos(3, 3);
  pos.col(0) = Eigen::Vector3d(0.0, 0.0, 0.0);
  pos.col(1) = Eigen::Vector3d(1.0, 0.0, 0.0);
  pos.col(2) = Eigen::Vector3d(2.0, 0.0, 0.0);
  Eigen::VectorXd times(2);
  times << 1.0, 1.0;
  const PolynomialTraj poly = PolynomialTraj::minSnapTraj(
      pos, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), times);
  traj.setPolynomial(poly);
  EXPECT_EQ(traj.type(), GlobalTrajectory::Type::kPolynomial);
  EXPECT_GT(traj.getTimeSum(), 0.0);
}
