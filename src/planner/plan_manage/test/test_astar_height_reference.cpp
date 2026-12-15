#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include <Eigen/Core>
#include <plan_manage/planner_manager.h>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/polynomial_traj.h>

namespace scan_planner
{
// 单测访问：只注入 A* 和管理器需要的内部成员，不启动完整规划节点。
class SCANPlannerManagerTestAccess
{
public:
  static void prepare(SCANPlannerManager &mgr, rclcpp::Node *node)
  {
    mgr.node_ = node;
    mgr.bspline_optimizer_rebound_ = std::make_unique<BsplineOptimizer>();
    mgr.bspline_optimizer_rebound_->a_star_ = std::make_shared<AStar>();
    // 本测试只验证高度参考构造与注入，不运行 A* 搜索；nullptr 地图即可。
    mgr.bspline_optimizer_rebound_->a_star_->initGridMap(nullptr, Eigen::Vector3i(32, 32, 32));
  }

  static bool updateHeightReference(SCANPlannerManager &mgr, const Eigen::Vector3d &start)
  {
    return mgr.updateAStarHeightReference(start);
  }

  static std::vector<Eigen::Vector3d> heightReference(SCANPlannerManager &mgr)
  {
    return mgr.bspline_optimizer_rebound_->a_star_->heightReference();
  }
};
}  // namespace scan_planner

TEST(AstarHeightReference, ManagerUsesCurrentGlobalReferenceInWorld)
{
  auto node = std::make_shared<rclcpp::Node>("astar_height_reference");
  scan_planner::SCANPlannerManager mgr;
  scan_planner::SCANPlannerManagerTestAccess::prepare(mgr, node.get());

  // 全局参考：10 s 内 x: 0→10，z: 0.5→1.5（速度连续，z 本身是线性）。
  const Eigen::Vector3d p0(0.0, 0.0, 0.5);
  const Eigen::Vector3d p1(10.0, 0.0, 1.5);
  const Eigen::Vector3d vel(1.0, 0.0, 0.1);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  const PolynomialTraj poly = PolynomialTraj::one_segment_traj_gen(
      p0, vel, zero, p1, vel, zero, 10.0);
  scan_planner::GlobalTrajectory gt;
  gt.setPolynomial(poly);
  gt.init();
  mgr.global_data_.setGlobalTraj(gt, node->now());
  mgr.global_data_.last_progress_time_ = 5.0;

  // 参考系→world 加 z=0.2；规划起点故意不在参考高度上（z=0.9），
  // 用来验证 height reference 取的是全局参考本身的 z，而不是起点混合后的 z。
  Eigen::Isometry3d ref_to_world = Eigen::Isometry3d::Identity();
  ref_to_world.translation().z() = 0.2;
  mgr.setReferenceTransform(ref_to_world);

  const Eigen::Vector3d start(0.0, 0.0, 0.9);
  ASSERT_TRUE(scan_planner::SCANPlannerManagerTestAccess::updateHeightReference(mgr, start));

  const auto ref = scan_planner::SCANPlannerManagerTestAccess::heightReference(mgr);
  ASSERT_GE(ref.size(), 2u);
  // t=0 的世界高度 = 0.5 + 0.2；t=5 的世界高度 = 1.0 + 0.2。
  EXPECT_NEAR(ref.front().z(), 0.7, 1e-6);
  EXPECT_NEAR(ref.back().z(), 1.2, 1e-6);
  EXPECT_LT(ref.front().x(), ref.back().x());
}

TEST(ReplanInitMode, CandidateOrderKeepsReuseGuideRandom)
{
  const auto with_reuse = scan_planner::replanCandidateOrder(true);
  ASSERT_EQ(with_reuse.size(), 3u);
  EXPECT_EQ(with_reuse[0], scan_planner::ReplanInitMode::kReuse);
  EXPECT_EQ(with_reuse[1], scan_planner::ReplanInitMode::kGuide);
  EXPECT_EQ(with_reuse[2], scan_planner::ReplanInitMode::kRandom);

  const auto without_reuse = scan_planner::replanCandidateOrder(false);
  ASSERT_EQ(without_reuse.size(), 2u);
  EXPECT_EQ(without_reuse[0], scan_planner::ReplanInitMode::kGuide);
  EXPECT_EQ(without_reuse[1], scan_planner::ReplanInitMode::kRandom);
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
