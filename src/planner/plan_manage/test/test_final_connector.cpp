// ============================================================================
// 文件：test/test_final_connector.cpp
//
// 【测什么】最终连接轨迹的 Z 必须来自全局参考路径高度剖面，不能使用起终点线性插值。
//
// 说明：最终 z 校验/修复已按配置冻结结论移除，这里只保留最终连接段的回归测试。
//
// 【怎么跑】
//   colcon test --packages-select scan_planner --ctest-args -R test_final_connector
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <plan_env/grid_map.h>
#include <plan_manage/planner_manager.h>

namespace scan_planner
{
// 仅单测：设置私有 node_ / 地图（header 里已声明 friend）。
class SCANPlannerManagerTestAccess
{
public:
  static void prepare(SCANPlannerManager &mgr, rclcpp::Node *node, GridMap::Ptr map)
  {
    mgr.node_ = node;
    mgr.grid_map_ = map;
  }
};
}  // namespace scan_planner

namespace
{

struct Fixture
{
  std::shared_ptr<rclcpp::Node> node;
  GridMap::Ptr map;
  std::unique_ptr<scan_planner::SCANPlannerManager> mgr;
};

// 一张全空闲的地图（只用于碰撞/占据查询），参数与 bspline_opt 的测试保持一致。
Fixture makeFixture(const std::string &name)
{
  auto node = std::make_shared<rclcpp::Node>(name);

  auto setd = [&](const std::string &n, double v) { node->declare_parameter<double>(n, v); };
  auto seti = [&](const std::string &n, int v) { node->declare_parameter<int>(n, v); };
  auto setb = [&](const std::string &n, bool v) { node->declare_parameter<bool>(n, v); };
  auto sets = [&](const std::string &n, const std::string &v) { node->declare_parameter<std::string>(n, v); };
  auto setv = [&](const std::string &n, const std::vector<double> &v) {
    node->declare_parameter<std::vector<double>>(n, v);
  };

  setd("grid_map.resolution", 0.05);
  setd("grid_map.sliding_map_size_x", 20.0);
  setd("grid_map.sliding_map_size_y", 20.0);
  setd("grid_map.sliding_map_size_z", 5.0);
  setd("grid_map.local_update_range_x", 10.0);
  setd("grid_map.local_update_range_y", 10.0);
  setd("grid_map.local_update_range_z", 2.5);
  setd("grid_map.obstacles_inflation_z_up", 0.1);
  setd("grid_map.obstacles_inflation_z_down", 0.4);
  setd("grid_map.double_cylinder_radius", 0.25);
  setd("grid_map.double_cylinder_offset", 0.18);
  setb("grid_map.tilt_collision_enable", false);
  setd("grid_map.self_filter_radius", 0.0);
  setb("grid_map.map_sliding_en", false);
  setd("grid_map.map_sliding_thresh", 0.2);
  setd("grid_map.fx", 387.229);
  setd("grid_map.fy", 387.229);
  setd("grid_map.cx", 321.046);
  setd("grid_map.cy", 243.450);
  setd("grid_map.depth_filter_maxdist", 3.0);
  setd("grid_map.depth_filter_mindist", 0.3);
  seti("grid_map.depth_filter_margin", 1);
  setd("grid_map.k_depth_scaling_factor", 1000.0);
  seti("grid_map.skip_pixel", 2);
  setd("grid_map.p_hit", 0.85);
  setd("grid_map.p_miss", 0.30);
  setd("grid_map.p_min", 0.12);
  setd("grid_map.p_max", 0.98);
  setd("grid_map.p_occ", 0.80);
  setd("grid_map.max_ray_length", 5.0);
  setd("grid_map.vis_height", 0.3);
  setb("grid_map.show_occ_time", false);
  sets("grid_map.frame_id", "world");
  sets("grid_map.sliding_map_frame_id", "sliding_map");
  setd("grid_map.ground_height", 0.0);
  sets("grid_map.sensor_type", "lidar");
  setb("grid_map.cloud_is_world", true);
  setb("grid_map.need_extrinsic", true);
  setv("grid_map.lidar_extrinsic_xyz", {0.0, 0.0, 0.0});
  setv("grid_map.lidar_extrinsic_rpy", {0.0, 0.0, 0.0});
  setv("grid_map.depth_extrinsic_xyz", {0.0, 0.0, 0.0});
  setv("grid_map.depth_extrinsic_rpy", {0.0, 0.0, 0.0});

  auto map = std::make_shared<GridMap>();
  map->initMap(node.get());
  map->resetBuffer();

  auto mgr = std::make_unique<scan_planner::SCANPlannerManager>();
  mgr->pp_.max_vel_ = 1.0;
  mgr->pp_.max_acc_ = 1.5;
  mgr->pp_.feasibility_tolerance_ = 0.5;
  mgr->pp_.max_head_mismatch_ = 0.30;
  scan_planner::SCANPlannerManagerTestAccess::prepare(*mgr, node.get(), map);

  return Fixture{node, map, std::move(mgr)};
}

}  // namespace

// ⑥ 最终连接轨迹的 Z 必须来自全局参考路径高度剖面，而不能是起终点线性插值。
TEST(FinalConnector, UsesGlobalReferenceHeightProfile)
{
  auto fx = makeFixture("final_connector_height");

  // 全局参考路径：起点→终点的 Z 相同（均为 0.5），但中间抬升到 0.8。
  //   这样“起终点线性 Z”是恒定 0.5，而正确实现应让最终连接轨迹的中间控制点
  //   跟随参考路径抬升；z=0 会落在 map 下边界（被 getInflateOccupancy 判成出图）。
  std::vector<Eigen::Vector3d> ref_points = {
      Eigen::Vector3d(0.0, 0.0, 0.5),
      Eigen::Vector3d(0.5, 0.0, 0.5),
      Eigen::Vector3d(0.85, 0.0, 0.5),
      Eigen::Vector3d(0.90, 0.0, 0.8),
      Eigen::Vector3d(0.95, 0.0, 0.8),
      Eigen::Vector3d(1.0, 0.0, 0.5)};
  ASSERT_TRUE(fx.mgr->global_data_.global_traj_.buildSpline(ref_points, 1.0, 0.1));
  fx.mgr->global_data_.global_duration_ =
      fx.mgr->global_data_.global_traj_.getTimeSum();
  ASSERT_GT(fx.mgr->global_data_.global_duration_, 1e-3);
  fx.mgr->setReferenceTransform(Eigen::Isometry3d::Identity());

  const Eigen::Vector3d start(0.85, 0.0, 0.5);
  const Eigen::Vector3d goal(1.0, 0.0, 0.5);
  ASSERT_TRUE(fx.mgr->planFinalConnector(start, goal));

  const Eigen::MatrixXd ctrl = fx.mgr->local_data_.position_traj_.getControlPoint();
  ASSERT_EQ(ctrl.cols(), 10) << "最终连接轨迹应使用 10 个控制点以承载高度剖面";
  for (int i = 0; i < 3; ++i)
  {
    EXPECT_NEAR(ctrl(0, i), start.x(), 1e-6);
    EXPECT_NEAR(ctrl(1, i), start.y(), 1e-6);
    EXPECT_NEAR(ctrl(2, i), start.z(), 1e-6);
    EXPECT_NEAR(ctrl(0, 9 - i), goal.x(), 1e-6);
    EXPECT_NEAR(ctrl(1, 9 - i), goal.y(), 1e-6);
    EXPECT_NEAR(ctrl(2, 9 - i), goal.z(), 1e-6);
  }

  // 中间控制点 Z 应明显高于“起终点线性插值”（线性应为 0.5）。
  double max_linear_deviation = 0.0;
  for (int i = 3; i <= 6; ++i)
  {
    const double alpha = static_cast<double>(i - 2) / 5.0;
    const double z_linear = start.z() + alpha * (goal.z() - start.z());
    max_linear_deviation =
        std::max(max_linear_deviation, std::abs(ctrl(2, i) - z_linear));
  }
  std::cout << "[final_connector_height] max_linear_deviation="
            << max_linear_deviation << " z3=" << ctrl(2, 3) << " z4=" << ctrl(2, 4)
            << " z5=" << ctrl(2, 5) << " z6=" << ctrl(2, 6) << std::endl;
  EXPECT_GT(max_linear_deviation, 0.03)
      << "最终连接轨迹 Z 仍是起终点线性插值，未使用全局参考路径高度";

  // pause 会把 global_duration_ 清 0，但 resume-at-goal 在重建全局轨迹前就要
  // 生成最终连接；只有缓存参考末端与目标一致时才可复用，不能复用到别的目标。
  fx.mgr->global_data_.global_duration_ = 0.0;
  ASSERT_TRUE(fx.mgr->planFinalConnector(start, goal))
      << "缓存全局参考末端与目标一致时，应能支撑 resume-at-goal 的最终连接";
  const Eigen::Vector3d stale_goal(3.0, 0.0, 0.5);
  EXPECT_FALSE(fx.mgr->planFinalConnector(start, stale_goal))
      << "缓存全局参考末端与目标不一致时必须拒绝复用";
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
