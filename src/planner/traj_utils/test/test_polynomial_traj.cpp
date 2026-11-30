// 多项式轨迹边界回归：陈旧的 t 越界、单段 minSnap、零时长不能产生 NaN。
#include <gtest/gtest.h>
#include <traj_utils/polynomial_traj.h>

namespace
{
PolynomialTraj make_two_segment()
{
  Eigen::MatrixXd pos(3, 3);
  pos.col(0) << 0.0, 0.0, 0.0;
  pos.col(1) << 1.0, 0.0, 0.0;
  pos.col(2) << 2.0, 0.0, 0.0;
  Eigen::VectorXd time(2);
  time << 1.0, 1.0;
  return PolynomialTraj::minSnapTraj(pos, Eigen::Vector3d::Zero(),
                                     Eigen::Vector3d::Zero(),
                                     Eigen::Vector3d::Zero(),
                                     Eigen::Vector3d::Zero(), time);
}
}  // namespace

TEST(PolynomialTraj, EvaluateBeyondDurationDoesNotIndexPastEnd)
{
  PolynomialTraj traj = make_two_segment();
  ASSERT_GT(traj.getTimeSum(), 0.0);
  // GlobalTrajData 允许 +1e-3 的时间余量；旧实现会 idx 越界。
  const Eigen::Vector3d at_end = traj.evaluate(traj.getTimeSum() + 1e-3);
  const Eigen::Vector3d at_exact = traj.evaluate(traj.getTimeSum());
  EXPECT_NEAR((at_end - at_exact).norm(), 0.0, 1e-9);
}

TEST(PolynomialTraj, MinSnapRejectsSingleSegmentAndZeroDuration)
{
  Eigen::MatrixXd single(3, 2);
  single.col(0) << 0.0, 0.0, 0.0;
  single.col(1) << 1.0, 0.0, 0.0;
  Eigen::VectorXd one(1);
  one << 1.0;
  EXPECT_EQ(PolynomialTraj::minSnapTraj(single, Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d::Zero(), one).getTimeSum(), 0.0);

  Eigen::MatrixXd pos(3, 3);
  pos.col(0) << 0.0, 0.0, 0.0;
  pos.col(1) << 1.0, 0.0, 0.0;
  pos.col(2) << 2.0, 0.0, 0.0;
  Eigen::VectorXd zero_time(2);
  zero_time << 0.0, 1.0;
  EXPECT_EQ(PolynomialTraj::minSnapTraj(pos, Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d::Zero(), zero_time).getTimeSum(), 0.0);
}

TEST(PolynomialTraj, OneSegmentRejectsZeroDuration)
{
  EXPECT_EQ(PolynomialTraj::one_segment_traj_gen(
                Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                Eigen::Vector3d::Zero(), Eigen::Vector3d(1, 0, 0),
                Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0.0)
                .getTimeSum(),
            0.0);
}
