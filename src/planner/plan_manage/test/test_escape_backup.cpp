// ============================================================================
// test_escape_backup.cpp
//
// 【A2 回归】低速后撤轨迹 EscapeBackup：
//   · 曲线必须真正穿过 start / target（旧实现的首/尾在 start+d/7、target-d/7）；
//   · 首尾速度为零（C'(0)=C'(T)=0）；
//   · 峰值速度/加速度不超过当前 pp_.max_vel_ / pp_.max_acc_；
//   · 时长不够时自动拉长（宁可慢，也要稳）。
// ============================================================================
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <plan_manage/planner_manager.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

namespace scan_planner
{
// 仅单测：设置私有 node_（header 里已声明 friend）。
class SCANPlannerManagerTestAccess
{
public:
  static void prepare(SCANPlannerManager &mgr, rclcpp::Node *node)
  {
    mgr.node_ = node;
  }
};
}  // namespace scan_planner

namespace
{

using scan_planner::SCANPlannerManager;

struct Fixture
{
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<SCANPlannerManager> mgr;

  Fixture(const std::string &name, double vmax, double amax)
  {
    node = std::make_shared<rclcpp::Node>(name);
    mgr = std::make_unique<SCANPlannerManager>();
    scan_planner::SCANPlannerManagerTestAccess::prepare(*mgr, node.get());
    mgr->pp_.max_vel_ = vmax;
    mgr->pp_.max_acc_ = amax;
    mgr->local_data_.traj_id_ = 0;
  }
};

double maxSpeed(const scan_planner::LocalTrajData &data)
{
  const double T = data.duration_;
  double vmax = 0.0;
  for (double t = 0.0; t <= T + 1e-9; t += 0.01)
    vmax = std::max(vmax, data.velocity_traj_.evaluateDeBoorT(std::min(t, T)).norm());
  return vmax;
}

double maxAcc(const scan_planner::LocalTrajData &data)
{
  const double T = data.duration_;
  double amax = 0.0;
  for (double t = 0.0; t <= T + 1e-9; t += 0.01)
    amax = std::max(amax, data.acceleration_traj_.evaluateDeBoorT(std::min(t, T)).norm());
  return amax;
}

// ① 端点 + 静止 + 限制：A2 的核心回归
TEST(EscapeBackup, EndpointsAtRest)
{
  Fixture fx("escape_backup_endpoints", 1.0, 1.5);
  const Eigen::Vector3d start(0.0, 0.0, 0.3);
  const Eigen::Vector3d target(-0.4, 0.1, 0.3);

  ASSERT_TRUE(fx.mgr->EscapeBackup(start, target, 3.0));
  const auto &data = fx.mgr->local_data_;
  const double T = data.duration_;
  EXPECT_GE(T, 3.0 - 1e-9) << "时长可以因限幅而拉长，但不应缩短";

  // 旧实现：C(0)=start+d/7、C(T)=target-d/7（约 0.059 m 偏差）
  EXPECT_NEAR((data.position_traj_.evaluateDeBoorT(0.0) - start).norm(), 0.0, 1e-9)
      << "曲线起点必须等于 start";
  EXPECT_NEAR((data.position_traj_.evaluateDeBoorT(T) - target).norm(), 0.0, 1e-9)
      << "曲线终点必须等于 target";

  // 首尾速度为零（首三点重复、末三点重复的直接结果）
  EXPECT_NEAR(data.velocity_traj_.evaluateDeBoorT(0.0).norm(), 0.0, 1e-9);
  EXPECT_NEAR(data.velocity_traj_.evaluateDeBoorT(T).norm(), 0.0, 1e-9);

  // 峰值仍在限制内
  EXPECT_LE(maxSpeed(data), 1.0 + 1e-6);
  EXPECT_LE(maxAcc(data), 1.5 + 1e-6);
}

// ② 请求时长太短时，必须自动拉长以满足速度/加速度限制
TEST(EscapeBackup, ExtendsDurationToRespectLimits)
{
  Fixture fx("escape_backup_limits", 0.30, 0.50);
  const Eigen::Vector3d start(0.0, 0.0, 0.3);
  const Eigen::Vector3d target(-0.4, 0.0, 0.3);

  ASSERT_TRUE(fx.mgr->EscapeBackup(start, target, 0.5));
  const auto &data = fx.mgr->local_data_;
  const double T = data.duration_;
  EXPECT_GT(T, 0.5 + 1e-6) << "0.4 m / 0.5 s 必然超限，实现应拉长时长";

  EXPECT_LE(maxSpeed(data), 0.30 + 1e-6);
  EXPECT_LE(maxAcc(data), 0.50 + 1e-6);

  EXPECT_NEAR((data.position_traj_.evaluateDeBoorT(0.0) - start).norm(), 0.0, 1e-9);
  EXPECT_NEAR((data.position_traj_.evaluateDeBoorT(T) - target).norm(), 0.0, 1e-9);
}

// ③ 后撤应保持直线（所有控制点共线）
TEST(EscapeBackup, StaysOnStraightLine)
{
  Fixture fx("escape_backup_line", 1.0, 1.5);
  const Eigen::Vector3d start(0.2, -0.1, 0.3);
  const Eigen::Vector3d target(-0.3, 0.4, 0.5);
  ASSERT_TRUE(fx.mgr->EscapeBackup(start, target, 3.0));

  const auto &data = fx.mgr->local_data_;
  const double T = data.duration_;
  const Eigen::Vector3d dir = (target - start).normalized();
  for (double t = 0.0; t <= T + 1e-9; t += 0.05)
  {
    const Eigen::Vector3d p = data.position_traj_.evaluateDeBoorT(std::min(t, T));
    const Eigen::Vector3d rel = p - start;
    const double along = rel.dot(dir);
    EXPECT_NEAR((rel - along * dir).norm(), 0.0, 1e-9) << "t=" << t;
  }
}

}  // namespace

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
