// ============================================================================
// 文件：test/test_bspline_trajectory_utils.cpp
//
// 标准轨迹消息转换的契约测试：
//   · 采样点的位置/速度/加速度与 B 样条求值一致；
//   · header、time_from_start 的语义（相对起始时刻、单调、末点对齐）；
//   · yaw 跟随速度方向；
//   · 退化/空轨迹不越界，至少产出一个点。
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include <Eigen/Eigen>

#include <bspline_opt/uniform_bspline.h>
#include <plan_manage/bspline_trajectory_utils.h>

namespace
{
using scan_planner::UniformBspline;

UniformBspline make_straight(double step, int count)
{
  Eigen::MatrixXd ctrl(3, count);
  for (int i = 0; i < count; ++i)
    ctrl.col(i) = Eigen::Vector3d(step * i, 0.0, 0.0);
  return UniformBspline(ctrl, 3, 0.1);
}
}  // namespace

TEST(BsplineTrajectoryUtils, SamplesMatchSplineEvaluation)
{
  UniformBspline traj = make_straight(0.5, 21);
  const double duration = traj.getTimeSum();
  ASSERT_GT(duration, 1.0);

  builtin_interfaces::msg::Time start;
  start.sec = 100;
  start.nanosec = 500000000;
  const auto msg = scan_planner::buildBsplineTrajectory(traj, start, "world", 0.05);

  ASSERT_GE(msg.points.size(), 2u);
  EXPECT_EQ(msg.header.frame_id, "world");
  EXPECT_EQ(msg.header.stamp.sec, 100);
  EXPECT_EQ(msg.header.stamp.nanosec, 500000000u);
  ASSERT_EQ(msg.joint_names.size(), 1u);

  UniformBspline velocity = traj.getDerivative();
  UniformBspline acceleration = velocity.getDerivative();

  double previous_t = -1.0;
  for (const auto &point : msg.points)
  {
    const double t = static_cast<double>(point.time_from_start.sec) +
                     1e-9 * static_cast<double>(point.time_from_start.nanosec);
    EXPECT_GE(t, previous_t);
    previous_t = t;

    const Eigen::VectorXd p = traj.evaluateDeBoorT(t);
    const Eigen::VectorXd v = velocity.evaluateDeBoorT(t);
    const Eigen::VectorXd a = acceleration.evaluateDeBoorT(t);

    ASSERT_EQ(point.transforms.size(), 1u);
    ASSERT_EQ(point.velocities.size(), 1u);
    ASSERT_EQ(point.accelerations.size(), 1u);

    EXPECT_NEAR(point.transforms[0].translation.x, p(0), 1e-9);
    EXPECT_NEAR(point.transforms[0].translation.y, p(1), 1e-9);
    EXPECT_NEAR(point.transforms[0].translation.z, p(2), 1e-9);
    EXPECT_NEAR(point.velocities[0].linear.x, v(0), 1e-9);
    EXPECT_NEAR(point.velocities[0].linear.y, v(1), 1e-9);
    EXPECT_NEAR(point.accelerations[0].linear.x, a(0), 1e-9);

    // 直线沿 +x：yaw = 0 → 四元数 (0,0,0,1)
    EXPECT_NEAR(point.transforms[0].rotation.z, 0.0, 1e-9);
    EXPECT_NEAR(point.transforms[0].rotation.w, 1.0, 1e-9);
  }

  // 第一个点 t=0，最后一个点对齐轨迹末端
  EXPECT_EQ(msg.points.front().time_from_start.sec, 0);
  EXPECT_EQ(msg.points.front().time_from_start.nanosec, 0u);
  const auto &last = msg.points.back().time_from_start;
  EXPECT_NEAR(static_cast<double>(last.sec) + 1e-9 * static_cast<double>(last.nanosec),
              duration, 1e-6);
}

TEST(BsplineTrajectoryUtils, YawFollowsVelocityDirection)
{
  Eigen::MatrixXd ctrl(3, 21);
  for (int i = 0; i < 21; ++i)
    ctrl.col(i) = Eigen::Vector3d(0.5 * i, 0.5 * i, 0.0);
  UniformBspline traj(ctrl, 3, 0.1);

  const auto msg = scan_planner::buildBsplineTrajectory(traj, builtin_interfaces::msg::Time(),
                                                        "world", 0.05);
  ASSERT_FALSE(msg.points.empty());
  // 速度方向 45° → yaw = pi/4 → z = sin(pi/8), w = cos(pi/8)
  const auto &q = msg.points.back().transforms[0].rotation;
  EXPECT_NEAR(q.z, std::sin(M_PI / 8.0), 1e-6);
  EXPECT_NEAR(q.w, std::cos(M_PI / 8.0), 1e-6);
}

TEST(BsplineTrajectoryUtils, DegenerateTrajectoryYieldsSingleZeroPoint)
{
  const UniformBspline empty;
  const auto msg = scan_planner::buildBsplineTrajectory(
      empty, builtin_interfaces::msg::Time(), "world", 0.0);

  ASSERT_EQ(msg.points.size(), 1u);
  EXPECT_NEAR(msg.points[0].transforms[0].translation.x, 0.0, 1e-12);
  EXPECT_EQ(msg.points[0].time_from_start.sec, 0);
  EXPECT_EQ(msg.points[0].time_from_start.nanosec, 0u);
}
