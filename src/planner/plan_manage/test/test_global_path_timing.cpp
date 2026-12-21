#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include <Eigen/Core>
#include <plan_manage/planner_manager.h>
#include <rclcpp/rclcpp.hpp>

namespace scan_planner
{
// 单测访问：只注入全局轨迹构建需要的最小成员，不启动完整规划节点。
class SCANPlannerManagerTestAccess
{
public:
  static void configure(SCANPlannerManager &mgr, rclcpp::Node *node, bool use_spline)
  {
    mgr.node_ = node;
    mgr.base_max_vel_ = 1.0;
    mgr.base_max_acc_ = 1.5;
    mgr.global_traj_use_spline_ = use_spline;
    mgr.global_traj_ramp_length_ = 1.0;
    mgr.pp_.max_vel_ = 1.0;
    mgr.pp_.max_acc_ = 1.5;
    // 方案一：关闭点预算抽稀，保持 polynomial 与 spline 的 solver 输入点数一致。
    mgr.pp_.global_path_max_points_ = 0;
    mgr.pp_.global_path_min_segments_ = 40;
    mgr.pp_.global_path_simplify_deviation_ = 0.25;
  }
};
}  // namespace scan_planner

TEST(GlobalPathTiming, SolverTimingIsFilledForBothGlobalTrajectoryTypes)
{
  auto node = std::make_shared<rclcpp::Node>("global_path_timing");
  const Eigen::Vector3d start(0.0, 0.0, 0.5);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();

  std::vector<Eigen::Vector3d> waypoints;
  for (int i = 1; i <= 40; ++i)
  {
    waypoints.emplace_back(0.5 * i, 0.2 * std::sin(0.2 * i), 0.5 + 0.01 * i);
  }

  for (bool use_spline : {false, true})
  {
    scan_planner::SCANPlannerManager mgr;
    scan_planner::SCANPlannerManagerTestAccess::configure(mgr, node.get(), use_spline);

    scan_planner::GlobalPathTiming timing;
    timing.path_begin = std::chrono::steady_clock::now();
    ASSERT_TRUE(mgr.planGlobalTrajWaypoints(
        start, zero, zero, waypoints, zero, zero, &timing));

    EXPECT_TRUE(timing.solver_called);
    EXPECT_EQ(timing.global_type, use_spline ? "spline" : "polynomial");
    EXPECT_EQ(timing.solver, use_spline ? "build_spline" : "min_snap");
    EXPECT_EQ(timing.solver_points, 41u);
    EXPECT_EQ(timing.solver_segments, 40u);
    EXPECT_LE(timing.solver_begin, timing.solver_end);
  }
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
