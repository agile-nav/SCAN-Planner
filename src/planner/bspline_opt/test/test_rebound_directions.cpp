// ============================================================================
// 文件：test/test_rebound_directions.cpp
//
// 【测什么】A3：优化中途发现新障碍时，为“碰撞段内每个控制点”计算推出方向。
//
// 【A3 是什么（一句话）】
//   旧实现用一个“段级的粘滞开关”判断“本控制点有没有找到交点”，并且交点变量
//   未初始化。于是段内第一个点找到交点之后，后面没有交点的点也会进入计算分支，
//   拿未初始化内存算出一个随机方向；同时 flag_temp 被置 true，连邻居方向都补不进来。
//
// 【本测试锁定的契约】
//   1) 只有自己找到交点的控制点才允许使用该交点；没有交点的点必须“继承”传播方向，
//      绝不能出现随机方向（旧实现下 direction[5..8] 与 direction[4] 不会相等）。
//   2) flag_temp[j] == true  <=>  direction[j] 非空（单一真相）。
//   3) 交点长度≈0（交点与控制点重合）时不得写方向，也不得清掉已有的传播种子。
//   4) 整段都没有交点时，seed = -1，所有方向为空（由调用方用障碍法线兜底）。
//
// 【怎么跑】
//   colcon test --packages-select bspline_opt
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>

namespace scan_planner
{
// 仅单测：访问私有成员（bspline_optimizer.h 里已声明 friend）。
class BsplineOptimizerTestAccess
{
public:
  static void prepare(BsplineOptimizer &opt, const Eigen::MatrixXd &points)
  {
    opt.cps_.clearance = opt.dist0_ > 0.0 ? opt.dist0_ : 0.2;
    opt.cps_.resize(static_cast<int>(points.cols()));
    opt.cps_.points = points;
  }
  static int assign(BsplineOptimizer &opt, int first, int second,
                    const std::vector<Eigen::Vector3d> &path)
  {
    return opt.assignReboundDirections(first, second, path);
  }
  static const ControlPoints &cps(const BsplineOptimizer &opt) { return opt.cps_; }
};
}  // namespace scan_planner

namespace
{

struct Fixture
{
  std::shared_ptr<rclcpp::Node> node;
  GridMap::Ptr map;
  std::unique_ptr<scan_planner::BsplineOptimizer> opt;
};

// 一张只用于碰撞查询的地图：默认全“未知”（膨胀层为 0，查询返回“可通行”）。
Fixture makeFixture(const std::string &name, bool astar_nearest_direction = true)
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

  setd("optimization.lambda_smooth", 1.0);
  setd("optimization.lambda_collision", 1.0);
  setd("optimization.lambda_feasibility", 0.1);
  setd("optimization.lambda_fitness", 1.0);
  setd("optimization.dist0", 0.2);
  setd("optimization.max_vel", 0.75);
  setd("optimization.max_acc", 1.5);
  seti("optimization.order", 3);
  setb("optimization.rebound_fallback_enable", true);
  setb("optimization.astar_nearest_direction_enable", astar_nearest_direction);

  auto map = std::make_shared<GridMap>();
  map->initMap(node.get());
  map->resetBuffer();

  auto opt = std::make_unique<scan_planner::BsplineOptimizer>();
  opt->setParam(node.get());
  opt->setEnvironment(map);
  opt->setLogger(node->get_logger());

  return Fixture{node, map, std::move(opt)};
}

// 沿 x 的直线控制点：P_i = (i*dx, y, z)
Eigen::MatrixXd straightLine(int cols, double y, double z, double dx)
{
  Eigen::MatrixXd p = Eigen::MatrixXd::Zero(3, cols);
  for (int i = 0; i < cols; ++i)
  {
    p(0, i) = i * dx;
    p(1, i) = y;
    p(2, i) = z;
  }
  return p;
}

// 本测试里所有“真实方向”都朝 +y
void expectUnitPlusY(const Eigen::Vector3d &d)
{
  for (int k = 0; k < 3; ++k)
    EXPECT_TRUE(std::isfinite(d(k))) << "方向含 NaN/Inf，k=" << k;
  EXPECT_NEAR(d.norm(), 1.0, 1e-9);
  EXPECT_NEAR(d.x(), 0.0, 1e-9);
  EXPECT_NEAR(d.y(), 1.0, 1e-9);
  EXPECT_NEAR(d.z(), 0.0, 1e-9);
}

void expectInvariant(const scan_planner::ControlPoints &cps, int n)
{
  for (int j = 0; j < n; ++j)
  {
    EXPECT_EQ(cps.flag_temp[j], !cps.direction[j].empty()) << "j=" << j;
    EXPECT_EQ(cps.base_point[j].size(), cps.direction[j].size()) << "j=" << j;
  }
}

}  // namespace

// ① 段内只有部分控制点与 A* 路径相交：其余点必须继承种子方向，不能是随机方向
TEST(ReboundDirections, PartialIntersectionsInheritSeed)
{
  auto fx = makeFixture("rebound_dir_partial");
  Eigen::MatrixXd pts = straightLine(10, 0.0, 0.30, 1.0);  // x = 0..9
  scan_planner::BsplineOptimizerTestAccess::prepare(*fx.opt, pts);

  // A* 路径只在 x∈[2.5, 4.5]、y=1 处经过；切线沿 x，所以只有 x=3、x=4 会相交
  std::vector<Eigen::Vector3d> path = {
      Eigen::Vector3d(2.5, 1.0, 0.30),
      Eigen::Vector3d(3.5, 1.0, 0.30),
      Eigen::Vector3d(4.5, 1.0, 0.30)};
  const int seed = scan_planner::BsplineOptimizerTestAccess::assign(*fx.opt, 1, 8, path);
  const scan_planner::ControlPoints &cps = scan_planner::BsplineOptimizerTestAccess::cps(*fx.opt);

  EXPECT_EQ(seed, 4) << "最后一个有交点的控制点应是 x=4 的 P4";

  for (int j : {3, 4})
  {
    ASSERT_EQ(cps.direction[j].size(), 1u) << "j=" << j;
    expectUnitPlusY(cps.direction[j].front());
    EXPECT_TRUE(cps.flag_temp[j]);
  }

  // 核心回归：没有交点的点必须等于传播方向（旧实现下这里是随机方向）
  for (int j = 5; j <= 8; ++j)
  {
    ASSERT_EQ(cps.direction[j].size(), 1u) << "j=" << j << " 应由传播填充";
    EXPECT_NEAR((cps.direction[j].front() - cps.direction[4].front()).norm(), 0.0, 1e-12)
        << "j=" << j;
  }
  for (int j = 1; j <= 2; ++j)
  {
    ASSERT_EQ(cps.direction[j].size(), 1u) << "j=" << j;
    EXPECT_NEAR((cps.direction[j].front() - cps.direction[3].front()).norm(), 0.0, 1e-12)
        << "j=" << j;
  }

  // 段外不写
  EXPECT_TRUE(cps.direction[0].empty());
  EXPECT_TRUE(cps.direction[9].empty());
  expectInvariant(cps, 10);
}

// ② 整段都没有交点：seed=-1，所有方向为空（交给调用方兜底）
TEST(ReboundDirections, NoIntersectionLeavesNoDirection)
{
  auto fx = makeFixture("rebound_dir_none");
  Eigen::MatrixXd pts = straightLine(10, 0.0, 0.30, 1.0);
  scan_planner::BsplineOptimizerTestAccess::prepare(*fx.opt, pts);

  // 路径只在 x∈[0.5,1.5]，与 x≥2 的控制点切线不相交
  std::vector<Eigen::Vector3d> path = {
      Eigen::Vector3d(0.5, 1.0, 0.30),
      Eigen::Vector3d(1.5, 1.0, 0.30)};
  const int seed = scan_planner::BsplineOptimizerTestAccess::assign(*fx.opt, 1, 8, path);
  const scan_planner::ControlPoints &cps = scan_planner::BsplineOptimizerTestAccess::cps(*fx.opt);

  EXPECT_EQ(seed, -1);
  for (int j = 1; j <= 8; ++j)
  {
    EXPECT_TRUE(cps.direction[j].empty()) << "j=" << j;
    EXPECT_FALSE(cps.flag_temp[j]) << "j=" << j;
  }
  expectInvariant(cps, 10);
}

// ③ 交点与控制点重合（length≈0）：不写方向、不清种子；后面的点仍由传播填充
TEST(ReboundDirections, ZeroLengthIntersectionKeepsSeed)
{
  auto fx = makeFixture("rebound_dir_zero_len");
  Eigen::MatrixXd pts = straightLine(10, 0.0, 0.30, 1.0);
  scan_planner::BsplineOptimizerTestAccess::prepare(*fx.opt, pts);

  // P3=(3,0)、P4=(4,0) 恰好落在 A* 路径上 → 它们的交点长度≈0
  std::vector<Eigen::Vector3d> path = {
      Eigen::Vector3d(2.0, 1.0, 0.30),
      Eigen::Vector3d(3.0, 0.0, 0.30),
      Eigen::Vector3d(4.0, 0.0, 0.30)};
  const int seed = scan_planner::BsplineOptimizerTestAccess::assign(*fx.opt, 1, 8, path);
  const scan_planner::ControlPoints &cps = scan_planner::BsplineOptimizerTestAccess::cps(*fx.opt);

  EXPECT_EQ(seed, 2) << "P3/P4 的交点与控制点重合，不应改写 seed（旧实现会把它清成 -1）";
  EXPECT_EQ(cps.direction[2].size(), 1u);
  expectUnitPlusY(cps.direction[2].front());

  for (int j : {3, 4})
  {
    ASSERT_EQ(cps.direction[j].size(), 1u) << "j=" << j << " 应由传播填充";
    EXPECT_NEAR((cps.direction[j].front() - cps.direction[2].front()).norm(), 0.0, 1e-12);
  }
  for (int j = 5; j <= 8; ++j)
  {
    ASSERT_EQ(cps.direction[j].size(), 1u) << "j=" << j << " 应由传播填充";
    EXPECT_NEAR((cps.direction[j].front() - cps.direction[2].front()).norm(), 0.0, 1e-12);
  }
  expectInvariant(cps, 10);
}

// ④ 段只跨 1 个控制点：没有“段内点”，必须走中点 corner case，方向由交点决定
TEST(ReboundDirections, SinglePointSegmentUsesCornerCase)
{
  auto fx = makeFixture("rebound_dir_single");
  Eigen::MatrixXd pts = straightLine(10, 0.0, 0.30, 1.0);
  scan_planner::BsplineOptimizerTestAccess::prepare(*fx.opt, pts);

  // 段 = [4,5]；A* 路径在 y=0.5 处越过 P4-P5 中点 x=4.5，
  // 交点 (4.5,0.5) 到中点 (4.5,0) 距离 0.5 > 0.01 → 有效
  std::vector<Eigen::Vector3d> path = {
      Eigen::Vector3d(4.0, 0.5, 0.30),
      Eigen::Vector3d(5.0, 0.5, 0.30)};
  const int seed = scan_planner::BsplineOptimizerTestAccess::assign(*fx.opt, 4, 5, path);
  const scan_planner::ControlPoints &cps = scan_planner::BsplineOptimizerTestAccess::cps(*fx.opt);

  EXPECT_EQ(seed, 4);
  ASSERT_EQ(cps.direction[4].size(), 1u);
  expectUnitPlusY(cps.direction[4].front());
  // 传播：P5 继承 P4 的方向
  ASSERT_EQ(cps.direction[5].size(), 1u);
  EXPECT_NEAR((cps.direction[5].front() - cps.direction[4].front()).norm(), 0.0, 1e-12);
  expectInvariant(cps, 10);
}

// ⑤ 同上，但交点恰好落在中点（偏移 <= 1cm）：corner case 必须拒绝，不能给出方向
TEST(ReboundDirections, SinglePointSegmentRejectsTinyOffset)
{
  auto fx = makeFixture("rebound_dir_single_degenerate", false);
  Eigen::MatrixXd pts = straightLine(10, 0.0, 0.30, 1.0);
  scan_planner::BsplineOptimizerTestAccess::prepare(*fx.opt, pts);

  // 路径 (4,1) -> (5,-1) 与 y=0 的交点正好是 (4.5,0)，即中点本身
  std::vector<Eigen::Vector3d> path = {
      Eigen::Vector3d(4.0, 1.0, 0.30),
      Eigen::Vector3d(5.0, -1.0, 0.30)};
  const int seed = scan_planner::BsplineOptimizerTestAccess::assign(*fx.opt, 4, 5, path);
  const scan_planner::ControlPoints &cps = scan_planner::BsplineOptimizerTestAccess::cps(*fx.opt);

  EXPECT_EQ(seed, -1);
  EXPECT_TRUE(cps.direction[4].empty());
  EXPECT_TRUE(cps.direction[5].empty());
  expectInvariant(cps, 10);
}

// ⑥ initControlPoints 的烟测：L2 把方向赋值移进共享函数后，整条“分段 + A* + 赋值”仍能跑通，
//   且不变量（flag_temp <-> direction 非空、方向是有限单位向量）成立。
TEST(ReboundDirections, InitControlPointsKeepsInvariants)
{
  auto fx = makeFixture("rebound_dir_init");
  fx.map->resetBuffer();

  // 一面 y∈[-0.6,0.6]、x∈[2,3] 的短墙；控制点在 y=0 沿 x 排开，必然撞上
  for (double x = 2.0; x <= 3.0 + 1e-9; x += 0.05)
    for (double y = -0.6; y <= 0.6 + 1e-9; y += 0.05)
      fx.map->setOccupied(Eigen::Vector3d(x, y, 0.30));

  fx.opt->a_star_.reset(new AStar);
  fx.opt->a_star_->initGridMap(fx.map, Eigen::Vector3i(64, 64, 32));
  // A* 碰撞查询 z 需要参考高度；这里测试的是平面场景。
  fx.opt->a_star_->setHeightReference(
      {Eigen::Vector3d(-5.0, 0.0, 0.30), Eigen::Vector3d(15.0, 0.0, 0.30)});

  Eigen::MatrixXd pts = straightLine(9, 0.0, 0.30, 1.0);  // x = 0..8
  const auto paths = fx.opt->initControlPoints(pts, true);
  const scan_planner::ControlPoints &cps = scan_planner::BsplineOptimizerTestAccess::cps(*fx.opt);

  EXPECT_FALSE(paths.empty()) << "应当至少识别出一段碰撞";
  int directed = 0;
  for (int j = 0; j < 9; ++j)
  {
    EXPECT_EQ(cps.flag_temp[j], !cps.direction[j].empty()) << "j=" << j;
    for (const auto &d : cps.direction[j])
    {
      EXPECT_TRUE(d.allFinite()) << "j=" << j;
      EXPECT_NEAR(d.norm(), 1.0, 1e-9) << "j=" << j;
    }
    if (!cps.direction[j].empty())
      ++directed;
  }
  // A* 可能失败、由障碍法线兜底；但无论如何，撞墙的点不应一个方向都没有。
  EXPECT_GT(directed, 0);
}

// ⑦ 打开 diag_verbose 只应增加日志，不得改变方向/种子
TEST(ReboundDirections, VerboseLoggingDoesNotChangeResult)
{
  auto fx = makeFixture("rebound_dir_verbose");
  Eigen::MatrixXd pts = straightLine(10, 0.0, 0.30, 1.0);
  std::vector<Eigen::Vector3d> path = {
      Eigen::Vector3d(2.5, 1.0, 0.30),
      Eigen::Vector3d(3.5, 1.0, 0.30),
      Eigen::Vector3d(4.5, 1.0, 0.30)};

  scan_planner::BsplineOptimizerTestAccess::prepare(*fx.opt, pts);
  fx.opt->setDiagContext(7, false);
  const int seed_quiet = scan_planner::BsplineOptimizerTestAccess::assign(*fx.opt, 1, 8, path);
  const Eigen::Vector3d dir_quiet =
      scan_planner::BsplineOptimizerTestAccess::cps(*fx.opt).direction[5].front();

  scan_planner::BsplineOptimizerTestAccess::prepare(*fx.opt, pts);
  fx.opt->setDiagContext(7, true);
  const int seed_verbose = scan_planner::BsplineOptimizerTestAccess::assign(*fx.opt, 1, 8, path);
  const scan_planner::ControlPoints &cps =
      scan_planner::BsplineOptimizerTestAccess::cps(*fx.opt);

  EXPECT_EQ(seed_quiet, seed_verbose);
  ASSERT_EQ(cps.direction[5].size(), 1u);
  EXPECT_NEAR((cps.direction[5].front() - dir_quiet).norm(), 0.0, 1e-12);
  expectInvariant(cps, 10);
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
