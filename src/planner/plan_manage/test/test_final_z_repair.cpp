// ============================================================================
// 文件：test/test_final_z_repair.cpp
//
// 【测什么】A1：refine 之后，最终的 z 安全修复必须作用在“正在被检查的那条曲线”上。
//
// 【A1 是什么（一句话）】
//   原实现里 refine 产出新控制点 B / 新 ts，检查的是曲线 B；但 z 修复改的却是
//   外层 ctrl_pts（refine 之前的 A），并用新 ts 把 A 重新展开 —— 检查、修改、展开
//   用的不是同一条曲线。现在 validateAndRepairFinalZ() 在每一轮都从
//   pos.getControlPoint() 取控制点，从结构上杜绝了这种错配。
//
// 【本测试锁定】
//   1) 修复只改 z，不改 x/y（若有人把外层另一条曲线的控制点传进来，y 断言会失败）；
//   2) 修复不改时间尺 ts；
//   3) 修复后不再存在 >0.20 m 的 z 跳变；
//   4) 本来就安全的曲线必须原样返回。
//
// 【怎么跑】
//   colcon test --packages-select scan_planner --ctest-args -R test_final_z_repair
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
// 仅单测：设置私有 node_ 并直接驱动 validateAndRepairFinalZ（header 里已声明 friend）。
class SCANPlannerManagerTestAccess
{
public:
  static void prepare(SCANPlannerManager &mgr, rclcpp::Node *node, GridMap::Ptr map)
  {
    mgr.node_ = node;
    mgr.grid_map_ = map;
  }
  static scan_planner::ReplanFailure repair(SCANPlannerManager &mgr, UniformBspline &pos,
                                            double ts)
  {
    return mgr.validateAndRepairFinalZ(pos, ts);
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

// 12 个控制点，x 间距 0.2，y 固定 0.7（用于检测“被另一条曲线替换”）。
//   high_z 与 0.30 的差构成一个“台阶”，用来触发 z 修复；修复是否收敛不影响本用例
//   （我们只校验“修复作用在同一条曲线上”，见下面的说明）。
Eigen::MatrixXd makeControls(double high_z)
{
  const int n = 12;
  Eigen::MatrixXd ctrl = Eigen::MatrixXd::Zero(3, n);
  for (int i = 0; i < n; ++i)
  {
    ctrl(0, i) = 0.2 * i;
    ctrl(1, i) = 0.70;
    ctrl(2, i) = (i >= 6) ? high_z : 0.30;
  }
  return ctrl;
}

}  // namespace

// ① z 异常时，修复必须作用在“正在被检查的那条曲线”上：
//    只允许改 z（x/y 原样），且不得改时间尺 ts。
//
//    说明：候选搜索（{j-1,j,j+1} × {avg,min,max,自由z}，取局部违规最小者）
//    通常能把这个台阶修好；若所有候选都不改善，会返回专用的 Z_REPAIR_STUCK。
//    无论哪种结果，本用例锁定 A1 的契约：
//      · 如果实现退回去用 refine 之前的控制点（测试里用 y=0.0 的“旧曲线”代表），
//        下面的 y 断言会立刻失败；
//      · 时间尺必须保持 refine 之后的 ts。
TEST(FinalZRepair, RepairKeepsInspectedCurveIdentity)
{
  auto fx = makeFixture("final_z_repair_identity");
  const double ts = 0.10;
  // 真正被检查/执行的曲线（refine 之后）：y=0.70 是它的“身份标记”
  const Eigen::MatrixXd refined = makeControls(0.80);

  scan_planner::UniformBspline pos(refined, 3, ts);
  pos.setLogger(fx.node->get_logger());
  pos.setPhysicalLimits(1.0, 1.5, 0.5);
  const double duration_before = pos.getTimeSum();

  const scan_planner::ReplanFailure repair_result =
      scan_planner::SCANPlannerManagerTestAccess::repair(*fx.mgr, pos, ts);
  const Eigen::MatrixXd after = pos.getControlPoint();

  ASSERT_EQ(after.cols(), refined.cols());
  EXPECT_NEAR(pos.getTimeSum(), duration_before, 1e-9) << "修复不得改变时间尺 ts";

  for (int j = 0; j < after.cols(); ++j)
  {
    EXPECT_NEAR(after(0, j), refined(0, j), 1e-12) << "x 被改动了，j=" << j;
    // 若修复作用在 refine 之前的曲线（y=0.0），这里会失败
    EXPECT_NEAR(after(1, j), 0.70, 1e-12) << "修复换成了另一条曲线，j=" << j;
  }

  if (repair_result == scan_planner::ReplanFailure::NONE)
  {
    // 修复成功时，它自己承诺“不再有 >0.20 m 的 z 跳变”
    double tm = 0.0, tmp = 0.0;
    pos.getTimeSpan(tm, tmp);
    double prev = pos.evaluateDeBoorT(tm).z();
    for (double t = tm + 0.05; t <= tmp + 1e-9; t += 0.05)
    {
      const double z = pos.evaluateDeBoorT(t).z();
      EXPECT_LE(std::abs(z - prev), 0.20 + 1e-9) << "t=" << t;
      prev = z;
    }
  }
  else
  {
    // 候选搜索也修不动时，必须是专用原因，而不是笼统的 REFINE_UNSAFE
    EXPECT_EQ(repair_result, scan_planner::ReplanFailure::Z_REPAIR_STUCK);
    GTEST_LOG_(INFO) << "候选搜索未收敛，返回 Z_REPAIR_STUCK（契约仍校验曲线身份）";
  }
}

// ② 本来就安全的曲线：必须原样返回（不得做无谓修改）
TEST(FinalZRepair, LeavesValidCurveUntouched)
{
  auto fx = makeFixture("final_z_repair_safe");
  const double ts = 0.10;
  const Eigen::MatrixXd ctrl = makeControls(0.30);

  scan_planner::UniformBspline pos(ctrl, 3, ts);
  pos.setLogger(fx.node->get_logger());
  pos.setPhysicalLimits(1.0, 1.5, 0.5);

  EXPECT_EQ(scan_planner::SCANPlannerManagerTestAccess::repair(*fx.mgr, pos, ts),
            scan_planner::ReplanFailure::NONE);

  const Eigen::MatrixXd after = pos.getControlPoint();
  ASSERT_EQ(after.cols(), ctrl.cols());
  for (int j = 0; j < after.cols(); ++j)
    for (int k = 0; k < 3; ++k)
      EXPECT_NEAR(after(k, j), ctrl(k, j), 1e-12) << "k=" << k << " j=" << j;
}

// ③ 全高障碍：改 z 无法消除占据 → 所有候选都不改善 → 专用 Z_REPAIR_STUCK
TEST(FinalZRepair, StuckReturnsDedicatedReason)
{
  auto fx = makeFixture("final_z_repair_stuck");

  // 一面“全高墙”：x∈[1.0,1.2]、y∈[0.6,0.8]、z∈[0,4]。
  // 曲线的 xy 必然穿过它；只改控制点的 z 无法改变 xy 交点，
  // 所以所有候选（含“上下自由 z”）的占据违规度都等于 baseline。
  for (double x = 1.0; x <= 1.2 + 1e-9; x += 0.1)
    for (double y = 0.6; y <= 0.8 + 1e-9; y += 0.1)
      for (double z = 0.0; z <= 4.0 + 1e-9; z += 0.1)
        fx.map->setOccupied(Eigen::Vector3d(x, y, z));

  const double ts = 0.10;
  const Eigen::MatrixXd ctrl = makeControls(0.30);  // 平直曲线，只有占据问题
  scan_planner::UniformBspline pos(ctrl, 3, ts);
  pos.setLogger(fx.node->get_logger());
  pos.setPhysicalLimits(1.0, 1.5, 0.5);

  const auto result = scan_planner::SCANPlannerManagerTestAccess::repair(*fx.mgr, pos, ts);
  EXPECT_EQ(result, scan_planner::ReplanFailure::Z_REPAIR_STUCK)
      << "改 z 无法消除全高墙的占据，必须返回专用原因而不是笼统的 REFINE_UNSAFE";

  // 修不动时不应乱改曲线
  const Eigen::MatrixXd after = pos.getControlPoint();
  ASSERT_EQ(after.cols(), ctrl.cols());
  for (int j = 0; j < after.cols(); ++j)
    for (int k = 0; k < 3; ++k)
      EXPECT_NEAR(after(k, j), ctrl(k, j), 1e-12) << "k=" << k << " j=" << j;
}

// ④ 诊断扫描：不同台阶高度下修复能否收敛（只打印，不强制要求每个高度都成功）。
//    目的：找出“单点候选 + 逐级扩窗”的能力边界，判断是否值得再加“斜坡候选”。
TEST(FinalZRepair, StepHeightSweep)
{
  auto fx = makeFixture("final_z_repair_sweep");
  const double ts = 0.10;
  for (double high : {0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00})
  {
    const Eigen::MatrixXd ctrl = makeControls(high);
    scan_planner::UniformBspline pos(ctrl, 3, ts);
    pos.setLogger(fx.node->get_logger());
    pos.setPhysicalLimits(1.0, 1.5, 0.5);

    const auto result = scan_planner::SCANPlannerManagerTestAccess::repair(*fx.mgr, pos, ts);

    // 修复后曲线上的最大 z 跳变 / 最大坡度（与修复判据同口径）
    double tm = 0.0, tmp = 0.0;
    pos.getTimeSpan(tm, tmp);
    double max_step = 0.0, max_slope = 0.0;
    for (double t = tm + 0.05; t <= tmp + 1e-9; t += 0.05)
    {
      const Eigen::Vector3d p = pos.evaluateDeBoorT(t);
      const Eigen::Vector3d q = pos.evaluateDeBoorT(std::max(tm, t - 0.05));
      const double dz = std::abs(p.z() - q.z());
      const double dxy = std::hypot(p.x() - q.x(), p.y() - q.y());
      max_step = std::max(max_step, dz);
      if (dxy > 0.05)
        max_slope = std::max(max_slope, dz / dxy);
    }
    const char *result_name = (result == scan_planner::ReplanFailure::NONE)
                                  ? "none"
                                  : scan_planner::replanFailureToString(result);
    std::cout << "[sweep] high=" << high << " result=" << result_name
              << " max_step=" << max_step << " max_slope=" << max_slope << std::endl;

    EXPECT_TRUE(result == scan_planner::ReplanFailure::NONE ||
                result == scan_planner::ReplanFailure::Z_REPAIR_STUCK);
    // 无论收敛与否，都不得换曲线（y 身份标记）
    const Eigen::MatrixXd after = pos.getControlPoint();
    ASSERT_EQ(after.cols(), ctrl.cols());
    for (int j = 0; j < after.cols(); ++j)
      EXPECT_NEAR(after(1, j), 0.70, 1e-12) << "high=" << high << " j=" << j;
  }
}

// ⑤ 轮数参数：默认 5；调到 8 后 high=1.0（Δz=0.7）应能收敛，证明参数生效
TEST(FinalZRepair, RoundBudgetIsConfigurable)
{
  auto fx = makeFixture("final_z_repair_rounds");
  fx.mgr->pp_.z_repair_max_rounds_ = 8;

  const double ts = 0.10;
  const Eigen::MatrixXd ctrl = makeControls(1.00);
  scan_planner::UniformBspline pos(ctrl, 3, ts);
  pos.setLogger(fx.node->get_logger());
  pos.setPhysicalLimits(1.0, 1.5, 0.5);

  EXPECT_EQ(scan_planner::SCANPlannerManagerTestAccess::repair(*fx.mgr, pos, ts),
            scan_planner::ReplanFailure::NONE)
      << "把 z_repair_max_rounds 调到 8 后，high=1.0 应能收敛";

  // 复原默认值（fixture 每个用例独立，这里显式复位便于阅读）
  fx.mgr->pp_.z_repair_max_rounds_ = 5;
}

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
