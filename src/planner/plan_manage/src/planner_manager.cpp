// ============================================================================
// 文件：src/planner/plan_manage/src/planner_manager.cpp
//
// 【这个文件是干什么的】
//   规划总管 SCANPlannerManager 的实现代码。整个系统“怎么算出一条轨迹”
//   都写在这里。最核心的函数是 reboundReplan()。
//
// 【reboundReplan() 里的五步流水线】（详细注释见函数内部）
//   1. 造一条初始猜测路径（多项式）
//   2. 把 z 拉平（四足走平地，高度按弧长线性变化）
//   3. 把一串点拟合成 B 样条（得到控制点）
//   4. 找出会碰障碍的段，用 A* 算出“往哪边推”的方向
//   5. 用 L-BFGS 优化控制点，得到平滑、无碰撞、满足速度限制的轨迹
//   最后：要是超速了就把时间拉长；仍不安全就整条丢弃不发布。
//
// 【建议阅读顺序】
//   initPlanModules() → reboundReplan() → updateTrajInfo() → 其它辅助函数
// ============================================================================
// #include <fstream>
// 依赖：本包的头文件（声明）+ std::chrono（计时，用来统计各阶段耗时）
#include <plan_manage/planner_manager.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <geometry_msgs/msg/point.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>
#include <plan_manage/goal_degrade_utils.h>
#include <plan_manage/guide_sampling_utils.h>
#include <plan_manage/reference_path_utils.h>
#include <plan_manage/trajectory_reuse_utils.h>

namespace scan_planner
{
  // 匿名命名空间：下面的函数只在本文件内部使用，外部看不见
  namespace
  {
    // 把路径上每个点的高度 z 重新赋值：从 start_z 到 target_z 按“走过的水平距离”线性变化。
    // 目的：四足在平地上行走，高度不该忽高忽低，统一成一条平缓的参考高度。
    void applyLinearZReference(std::vector<Eigen::Vector3d> &points, const double start_z, const double target_z)
    {
      // 情况1：路径是空的 → 直接返回，防止后面越界访问
      if (points.empty())
        return;

      // 情况2：只有一个点 → 高度直接设成起点高度
      if (points.size() == 1)
      {
        points.front()(2) = start_z;
        return;
      }

      // 第一步：为每个点累计“从起点走到它，水平方向一共走了多远”
      std::vector<double> accumulated_xy_length(points.size(), 0.0);
      // 逐点向右累加：本点到上一点的水平距离（只取 x、y，不管高度）
      for (size_t i = 1; i < points.size(); ++i)
      {
        accumulated_xy_length[i] = accumulated_xy_length[i - 1] +
                                   (points[i].head<2>() - points[i - 1].head<2>()).norm();
      }

      // 第二步：整条路径的水平总长度（最后一项就是总和）
      const double total_xy_length = accumulated_xy_length.back();
      // 第三步：按“已走的比例”给每个点重新指定高度
      for (size_t i = 0; i < points.size(); ++i)
      {
        // ratio = 这个点走完全程的百分之几（0~1）。总长为 0 时退化成“按序号平均分”
        const double ratio = total_xy_length > 1e-6
                                 ? accumulated_xy_length[i] / total_xy_length
                                 : static_cast<double>(i) / static_cast<double>(points.size() - 1);
        // 高度 = 起点高度 + 比例 × (目标高度 - 起点高度)，也就是线性插值
        points[i](2) = start_z + ratio * (target_z - start_z);
      }

      // 最后把首尾两个点的高度强制对齐，消除浮点误差
      points.front()(2) = start_z;
      points.back()(2) = target_z;
    }
  } // namespace

  // SECTION interfaces for setup and query

  // 构造函数：目前不需要做任何事
  SCANPlannerManager::SCANPlannerManager() {}

  // 析构函数：只打印一行调试信息
  SCANPlannerManager::~SCANPlannerManager() {}

  // 初始化：读参数（最大速度/加速度等）、创建栅格地图并初始化、
  // 创建 B 样条优化器并注入地图、创建 A* 并设定搜索池大小。
  void SCANPlannerManager::initPlanModules(rclcpp::Node *node, PlanningVisualization::Ptr vis)
  {
    // 记住节点指针，后面读参数、发日志都要用它
    node_ = node;
    /* read algorithm parameters */
    // 小工具 lambda：读取一个 double 参数（没声明过就先声明，再取值）
    const auto get_double = [node](const std::string &name, double default_value) {
      if (!node->has_parameter(name)) node->declare_parameter<double>(name, default_value);
      return node->get_parameter(name).as_double();
    };
    if (!node->has_parameter("optimization.failure_debug"))
      node->declare_parameter<bool>("optimization.failure_debug", false);
    failure_debug_enable_ = node->get_parameter("optimization.failure_debug").as_bool();
    // 依次读取全部参数。名字对应 common.yaml 里的 manager.* 和 optimization.*
    pp_.max_vel_ = get_double("manager.max_vel", -1.0);
    pp_.max_acc_ = get_double("manager.max_acc", -1.0);
    pp_.max_jerk_ = get_double("manager.max_jerk", -1.0);
    pp_.vel_tolerance_ = get_double("optimization.vel_tolerance", 1.0);
    pp_.acc_tolerance_ = get_double("optimization.acc_tolerance", 1.0);
    pp_.feasibility_tolerance_ = get_double("manager.feasibility_tolerance", 0.0);
    pp_.ctrl_pt_dist = get_double("manager.control_points_distance", -1.0);
    auto get_int = [&](const std::string &name, int default_value) {
      if (!node->has_parameter(name)) node->declare_parameter<int>(name, default_value);
      return node->get_parameter(name).as_int();
    };
    pp_.guide_min_points_ = get_int("manager.guide_min_points", 8);
    pp_.guide_max_points_ = get_int("manager.guide_max_points", 40);
    pp_.guide_min_step_ = get_double("manager.guide_min_step", 0.05);
    pp_.guide_max_step_ = get_double("manager.guide_max_step", 0.50);
    auto get_bool = [&](const std::string &name, bool default_value) {
      if (!node->has_parameter(name)) node->declare_parameter<bool>(name, default_value);
      return node->get_parameter(name).as_bool();
    };
    pp_.reuse_previous_traj_ = get_bool("fsm.reuse_previous_traj", true);
    pp_.local_poly_fallback_ = get_bool("fsm.local_poly_fallback", true);
    // 全局参考路径点数预算：防止 mode3 稠密长路径在 minSnapTraj 里阻塞分钟级。
    //   0 = 关闭（保持旧行为）；>=20 生效。具体算法见 reference_path_utils.h。
    pp_.global_path_max_points_ = get_int("fsm.global_path_max_points", 80);
    pp_.global_path_min_segments_ = get_int("fsm.global_path_min_segments", 40);
    pp_.global_path_simplify_deviation_ =
        get_double("fsm.global_path_simplify_deviation", 0.25);
    if (pp_.global_path_max_points_ != 0 && pp_.global_path_max_points_ < 20)
      throw std::runtime_error(
          "fsm.global_path_max_points must be 0 (disabled) or >= 20");
    if (pp_.global_path_min_segments_ < 9)
      throw std::runtime_error("fsm.global_path_min_segments must be >= 9");
    if (pp_.global_path_max_points_ > 0)
      pp_.global_path_min_segments_ =
          std::min(pp_.global_path_min_segments_, pp_.global_path_max_points_ - 1);
    if (!std::isfinite(pp_.global_path_simplify_deviation_) ||
        pp_.global_path_simplify_deviation_ <= 0.0)
      throw std::runtime_error(
          "fsm.global_path_simplify_deviation must be positive and finite");
    RCLCPP_INFO(node->get_logger(),
                "[GlobalTraj] event=config max_points=%d min_segments=%d deviation=%.2fm",
                pp_.global_path_max_points_, pp_.global_path_min_segments_,
                pp_.global_path_simplify_deviation_);

    // 全局参考轨迹实现：polynomial（默认）| spline。
    //   spline 是插值型三次样条（C²、过所有点、O(N) 构建），
    //   与 min-jerk 多项式共用同一套 evaluate 接口（见 GlobalTrajectory）。
    if (!node->has_parameter("manager.global_traj_type"))
      node->declare_parameter<std::string>("manager.global_traj_type", "polynomial");
    const std::string global_traj_type =
        node->get_parameter("manager.global_traj_type").as_string();
    GlobalTrajectory::Type parsed_global_traj_type;
    if (!GlobalTrajectory::typeFromString(global_traj_type, &parsed_global_traj_type))
      throw std::runtime_error(
          "manager.global_traj_type must be 'polynomial' or 'spline'");
    global_traj_use_spline_ = (parsed_global_traj_type == GlobalTrajectory::Type::kSpline);
    global_traj_ramp_length_ = get_double("manager.global_traj_ramp_length", 1.0);
    if (!std::isfinite(global_traj_ramp_length_) || global_traj_ramp_length_ < 0.0)
      throw std::runtime_error(
          "manager.global_traj_ramp_length must be non-negative and finite");
    RCLCPP_INFO(node->get_logger(),
                "[GlobalTraj] event=config_type type=%s ramp=%.2fm",
                GlobalTrajectory::typeName(parsed_global_traj_type),
                global_traj_ramp_length_);
    pp_.planning_horizon_ = get_double("manager.planning_horizon", 5.0);
    pp_.max_time_stretch_ = get_double("optimization.max_time_stretch", 2.0);
    pp_.max_head_mismatch_ = get_double("optimization.max_head_mismatch", 0.30);
    pp_.z_repair_max_rounds_ = get_int("optimization.z_repair_max_rounds", 5);
    pp_.final_z_check_enable_ = get_bool("optimization.final_z_check_enable", false);
    if (pp_.z_repair_max_rounds_ < 1 || pp_.z_repair_max_rounds_ > 20)
    {
      const int clamped = std::clamp(pp_.z_repair_max_rounds_, 1, 20);
      RCLCPP_WARN(node->get_logger(),
                  "[params] optimization.z_repair_max_rounds=%d out of [1,20]; clamped to %d",
                  pp_.z_repair_max_rounds_, clamped);
      pp_.z_repair_max_rounds_ = clamped;
    }

    // 【启动期校验】物理限制漏配会让后续所有除法/容差计算失去意义：
    //   · checkFeasibility 里 ratio = max(max_vel/limit_vel_, sqrt(|max_acc|/limit_acc_))，
    //     limit 为 0 时得到 inf，为负时得到负数或 NaN（NaN 比较恒 false，
    //     连 max_time_stretch 的拒绝分支都不会触发）；
    //   · lengthenTime 会把 NaN 传播进节点向量，整条轨迹不可用。
    //   这些参数在 yaml 里必须显式给出（代码默认 -1.0 是"必须由配置提供"的哨兵值），
    //   与其在下游容忍 NaN，不如在入口直接拒绝启动。
    if (!std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.0)
      throw std::runtime_error("manager.max_vel must be a positive finite number (m/s)");
    if (!std::isfinite(pp_.max_acc_) || pp_.max_acc_ <= 0.0)
      throw std::runtime_error("manager.max_acc must be a positive finite number (m/s^2)");
    if (!std::isfinite(pp_.ctrl_pt_dist) || pp_.ctrl_pt_dist <= 0.0)
      throw std::runtime_error("manager.control_points_distance must be a positive finite number (m)");
    if (!std::isfinite(pp_.feasibility_tolerance_) || pp_.feasibility_tolerance_ < 0.0)
      throw std::runtime_error("manager.feasibility_tolerance must be a non-negative finite number");
    // 两个容差是"加法"语义（limit + tolerance），必须非负有限：
    //   为负会让 checkDynamicFeasibility 的门槛低于名义限制，
    //   为 NaN 则所有比较恒为 false，等于完全跳过动态可行性检查。
    if (!std::isfinite(pp_.vel_tolerance_) || pp_.vel_tolerance_ < 0.0)
      throw std::runtime_error("optimization.vel_tolerance must be a non-negative finite number (m/s)");
    if (!std::isfinite(pp_.acc_tolerance_) || pp_.acc_tolerance_ < 0.0)
      throw std::runtime_error("optimization.acc_tolerance must be a non-negative finite number (m/s^2)");

    // 记录基准物理限制：地形限速只允许在基准值之下调整。
    base_max_vel_ = pp_.max_vel_;
    base_max_acc_ = pp_.max_acc_;

    // 轨迹编号从 0 开始
    local_data_.traj_id_ = 0;
    // 创建栅格地图对象；initMap 里会读参数、订阅传感器话题、建定时器
    grid_map_.reset(new GridMap);
    grid_map_->initMap(node_);

    // 创建 B 样条优化器，并把参数、地图、A* 全部注入给它
    bspline_optimizer_rebound_.reset(new BsplineOptimizer);
    bspline_optimizer_rebound_->setLogger(node->get_logger());
    bspline_optimizer_rebound_->setParam(node_);
    bspline_optimizer_rebound_->setEnvironment(grid_map_);
    bspline_optimizer_rebound_->setFailureDebugEnable(failure_debug_enable_);
    failure_debug_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/planning/failure_debug", rclcpp::QoS(1).transient_local());
    if (failure_debug_enable_)
      RCLCPP_INFO(node_->get_logger(),
                  "[opt] failure_debug enabled, publish on /planning/failure_debug");
    bspline_optimizer_rebound_->a_star_.reset(new AStar);
    bspline_optimizer_rebound_->a_star_->setLogger(node->get_logger());
    // A* 搜索池按 XY 边长 + Z 深度参数化，默认保持本分支原来的 160×160×100。
    // 池子以"当前这一段的中点"为中心，物理覆盖 = 边长 × 分辨率：
    //   160 格 × 0.05 m = 8 m（XY 每侧 ±4.0 m）；100 格 × 0.05 m = 5 m（Z 每侧 ±2.5 m）。
    // 池子偏小时 A* 会以 SEARCH_ERR 搜不到路（日志里 "A-star failed ... (ret=2)"）。
    // 内存 ≈ XY² × Z × 48 B：160×160×100 ≈ 123 MB；160×160×160 ≈ 197 MB。
    {
      if (!node->has_parameter("manager.a_star_pool_size"))
        node->declare_parameter<int>("manager.a_star_pool_size", 160);
      if (!node->has_parameter("manager.a_star_pool_z"))
        node->declare_parameter<int>("manager.a_star_pool_z", 100);
      const int pool_xy = std::max(32, static_cast<int>(node->get_parameter("manager.a_star_pool_size").as_int()));
      const int pool_z = std::max(32, static_cast<int>(node->get_parameter("manager.a_star_pool_z").as_int()));
      RCLCPP_INFO(node->get_logger(),
                  "[Astar] pool=%dx%dx%d  覆盖=±%.2f(x) ±%.2f(y) ±%.2f(z) m  约 %.0f MB",
                  pool_xy, pool_xy, pool_z,
                  pool_xy * grid_map_->getResolution() * 0.5,
                  pool_xy * grid_map_->getResolution() * 0.5,
                  pool_z * grid_map_->getResolution() * 0.5,
                  pool_xy * pool_xy * pool_z * 48.0 / 1e6);
      bspline_optimizer_rebound_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(pool_xy, pool_xy, pool_z));
    }

    // 保存可视化对象（在 RViz 里画轨迹、目标点）
    visualization_ = vis;
  }

  // 运行时速度/加速度限制：地形速度调节器在检测到楼梯时调用。
  //   · 只在基准值之下调整，绝不放大；
  //   · 同时同步给 B 样条优化器，避免"规划器降速、优化器仍按高速惩罚"的不一致；
  //   · 规划器内部所有 pp_.max_vel_/max_acc_ 的使用会自动跟随。
  void SCANPlannerManager::setRuntimeLimits(double max_vel, double max_acc)
  {
    if (!std::isfinite(max_vel) || !std::isfinite(max_acc) || base_max_vel_ <= 0.0 ||
        base_max_acc_ <= 0.0)
      return;

    // 不低于一个很小的正数：0 会让 ts = ctrl_pt_dist / max_vel 变成 inf。
    constexpr double kMinLimit = 0.05;
    pp_.max_vel_ = std::clamp(max_vel, kMinLimit, base_max_vel_);
    pp_.max_acc_ = std::clamp(max_acc, kMinLimit, base_max_acc_);

    if (bspline_optimizer_rebound_)
      bspline_optimizer_rebound_->setRuntimeLimits(pp_.max_vel_, pp_.max_acc_);
  }
  // 发布失败调试 MarkerArray：
  //   青色 = 失败初始 B 样条；灰色 = 最终 B 样条；
  //   红色/橙色 = 沿曲线采样、真正被膨胀层判碰撞的点；
  //   品红/深灰 = 初始/最终控制点。
  void SCANPlannerManager::publishFailureDebug(const FailureDebug &debug)
  {
    if (!failure_debug_pub_ || !debug.valid)
      return;

    visualization_msgs::msg::MarkerArray arr;
    const auto stamp = node_->now();
    int next_id = 0;

    // 清掉上一轮失败调试标记，避免不同失败案例的旧点叠加
    {
      visualization_msgs::msg::Marker clear;
      clear.header.frame_id = "world";
      clear.header.stamp = stamp;
      clear.action = visualization_msgs::msg::Marker::DELETEALL;
      arr.markers.push_back(clear);
    }

    auto point_msg = [](const Eigen::Vector3d &p) {
      geometry_msgs::msg::Point q;
      q.x = p.x(); q.y = p.y(); q.z = p.z();
      return q;
    };

    auto add_line = [&](const std::string &ns,
                        const std::vector<Eigen::Vector3d> &pts,
                        const std::array<float, 4> &rgba,
                        float width) {
      if (pts.size() < 2)
        return;
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "world";
      m.header.stamp = stamp;
      m.ns = ns;
      m.id = next_id++;
      m.type = visualization_msgs::msg::Marker::LINE_STRIP;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.scale.x = width;
      m.color.r = rgba[0];
      m.color.g = rgba[1];
      m.color.b = rgba[2];
      m.color.a = rgba[3];
      for (const auto &p : pts)
        m.points.push_back(point_msg(p));
      arr.markers.push_back(m);
    };

    auto add_spheres = [&](const std::string &ns,
                           const std::vector<Eigen::Vector3d> &pts,
                           const std::array<float, 4> &rgba,
                           float size) {
      if (pts.empty())
        return;
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "world";
      m.header.stamp = stamp;
      m.ns = ns;
      m.id = next_id++;
      m.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = m.scale.z = size;
      m.color.r = rgba[0];
      m.color.g = rgba[1];
      m.color.b = rgba[2];
      m.color.a = rgba[3];
      for (const auto &p : pts)
        m.points.push_back(point_msg(p));
      arr.markers.push_back(m);
    };

    // 失败初始猜测
    add_line("failure_debug_initial_curve", debug.initial_curve,
             {0.0f, 1.0f, 1.0f, 1.0f}, 0.035f);
    add_spheres("failure_debug_initial_hits", debug.initial_collision_samples,
                {1.0f, 0.0f, 0.0f, 1.0f}, 0.10f);

    // 失败时最终结果
    add_line("failure_debug_final_curve", debug.final_curve,
             {0.6f, 0.6f, 0.6f, 0.9f}, 0.025f);
    add_spheres("failure_debug_final_hits", debug.final_collision_samples,
                {1.0f, 0.5f, 0.0f, 0.9f}, 0.07f);

    // 控制点
    std::vector<Eigen::Vector3d> initial_cps;
    for (int i = 0; i < debug.initial_cps.cols(); ++i)
      initial_cps.push_back(debug.initial_cps.col(i));
    add_spheres("failure_debug_initial_cps", initial_cps,
                {1.0f, 0.0f, 1.0f, 0.85f}, 0.11f);

    std::vector<Eigen::Vector3d> final_cps;
    for (int i = 0; i < debug.final_cps.cols(); ++i)
      final_cps.push_back(debug.final_cps.col(i));
    add_spheres("failure_debug_final_cps", final_cps,
                {0.45f, 0.45f, 0.45f, 0.7f}, 0.07f);

    failure_debug_pub_->publish(arr);
    RCLCPP_INFO(node_->get_logger(),
                "[opt] event=failure_debug rid=%llu initial_pts=%zu initial_hits=%zu final_hits=%zu",
                static_cast<unsigned long long>(debug.rid),
                debug.initial_curve.size(),
                debug.initial_collision_samples.size(),
                debug.final_collision_samples.size());
  }

  // !SECTION

  // SECTION rebond replanning

  // ==========================================================================
  // 【全系统最核心的函数】reboundReplan()：重新规划一条局部轨迹。
  //   rebound 意为“弹回/绕开”，即让轨迹绕开障碍物。
  //
  // 输入：起点(位置/速度/加速度)、局部目标(位置/速度)、两个开关标志。
  // 返回：true = 规划成功（轨迹会被发布并执行）；false = 失败（本轮放弃）。
  //
  // 内部按 5 个 STEP 顺序执行（下面每步都有注释）。
  // 只要任何一步判断为“不安全/不可行”，就返回 false，绝不发布坏轨迹。
  // ==========================================================================
  // 沿全局轨迹从离 start 最近的时刻采样到本次局部目标时刻。
  // 这是初始路径主段和剩余轨迹连接段共用的唯一引导采样入口。
  bool SCANPlannerManager::sampleGlobalGuidePath(
      const Eigen::Vector3d &start, double ts, std::vector<Eigen::Vector3d> &points)
  {
    points.clear();
    const double duration = global_data_.global_duration_;
    if (duration <= 1e-3 || ts <= 1e-3)
      return false;
    auto to_world = [&](const Eigen::Vector3d &reference_point) {
      return reference_to_world_ * reference_point;
    };
    double t_start = 0.0;
    double min_dist = std::numeric_limits<double>::infinity();
    constexpr double project_step = 0.05;
    for (double gt = 0.0; gt <= duration; gt += project_step)
    {
      const double d = (to_world(global_data_.global_traj_.evaluate(gt)) - start).norm();
      if (d < min_dist)
      {
        min_dist = d;
        t_start = gt;
      }
    }
    const double t_target = std::clamp(global_data_.last_progress_time_, 0.0, duration);
    if (t_target <= t_start + ts)
      return false;

    // 按空间等距重采样：不能按时间步长 ts 采样。
    //   地形限速会把 ts 变大；若再用 ts 采样全局轨迹，
    //   控制点会被拉得很稀，再拟出高速轨迹。
    const double min_step = pp_.guide_min_step_;
    const double max_step = pp_.guide_max_step_;
    const double base_step = std::clamp(std::max(min_step, pp_.ctrl_pt_dist), min_step, max_step);
    // 【local_planner 式 0.5 m 起点混合】
    //   机器人横向偏出全局路径时，初始路径第一段不要直接斜切回全局线；
    //   在离起点 0.5 m 内用二次衰减把偏移平滑吸回去，首点仍强制为 start。
    const Eigen::Vector3d raw_start =
        to_world(global_data_.global_traj_.evaluate(t_start));
    const Eigen::Vector3d start_offset = start - raw_start;
    auto blend_start = [&](const Eigen::Vector3d &p) {
      const double d = (p - start).head<2>().norm();
      const double blend = std::max(0.0, 1.0 - d / 0.5);
      return p + blend * blend * start_offset;
    };
    auto collect_with_step = [&](double step, std::vector<Eigen::Vector3d> &out) {
      out.clear();
      out.push_back(start);
      double accumulated = 0.0;
      Eigen::Vector3d prev_pt = start;
      for (double gt = t_start + project_step; gt < t_target; gt += project_step)
      {
        const Eigen::Vector3d cur_pt = to_world(global_data_.global_traj_.evaluate(gt));
        accumulated += (cur_pt - prev_pt).head<2>().norm();
        prev_pt = cur_pt;
        if (accumulated >= step)
        {
          out.push_back(blend_start(cur_pt));
          accumulated = 0.0;
        }
      }
      out.push_back(blend_start(to_world(global_data_.global_traj_.evaluate(t_target))));
    };

    collect_with_step(base_step, points);
    const double adjusted_step = guideAdjustedSpatialStep(
        base_step, static_cast<int>(points.size()), pp_.guide_min_points_,
        pp_.guide_max_points_, min_step, max_step);
    if (std::abs(adjusted_step - base_step) > 1e-6)
      collect_with_step(adjusted_step, points);
    return points.size() >= 7;
  }

  bool SCANPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit, bool flag_randomPolyTraj)
  {

    // 下面几行只是调试打印：每次调用打一条分隔线并显示起终点
    last_failure_ = ReplanFailure::NONE;
    static int count = 0;
    RCLCPP_DEBUG(node_->get_logger(),
                "[rebo replan] #%d rid=%llu start=(%.2f,%.2f,%.2f) vel=(%.2f,%.2f,%.2f) "
                "goal=(%.2f,%.2f,%.2f) target_vel=(%.2f,%.2f,%.2f)",
                count++, static_cast<unsigned long long>(diag_rid_),
                start_pt(0), start_pt(1), start_pt(2), start_vel(0), start_vel(1), start_vel(2),
                local_target_pt(0), local_target_pt(1), local_target_pt(2),
                local_target_vel(0), local_target_vel(1), local_target_vel(2));

    // 【提前退出】起点离目标不到 0.2 米 → 已经到地方了，没必要再规划
    if ((start_pt - local_target_pt).norm() < 0.2)
    {
      RCLCPP_INFO(node_->get_logger(), "[diag] rid=%llu event=close_to_goal start=(%.2f,%.2f,%.2f) target=(%.2f,%.2f,%.2f)",
                  static_cast<unsigned long long>(diag_rid_), start_pt(0), start_pt(1), start_pt(2),
                  local_target_pt(0), local_target_pt(1), local_target_pt(2));
      last_failure_ = ReplanFailure::CLOSE_TO_GOAL;
      // 记一次“连续失败”，用于触发退避策略
      continuous_failures_count_++;
      return false;
    }

    // 开始计时（分别统计 准备/优化/细化 三个阶段）
    auto t_start = std::chrono::steady_clock::now();
    double t_init = 0.0, t_opt = 0.0, t_refine = 0.0;

    // ================= STEP 1：准备一条初始路径 =================
    /*** STEP 1: INIT ***/
    // ts = 相邻控制点的时间间隔。离目标很近(x5)时放大时间，避免速度爆表
    double ts = (start_pt - local_target_pt).norm() > 0.1 ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.2 : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
    // point_set：初始路径离散出的一串点；start_end_derivatives：起点终点速度/加速度
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    // flag_first_call：是否第一次规划；flag_force_polynomial：是否强制改用多项式
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool force_initial_from_global = false;
    bool flag_regenerate = false;
    // 用 do-while 包住：万一初始路径不合理，就设 flag_regenerate 重来一次
    do
    {
      // 每轮开始先清空上一轮留下的数据
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      // 【情况 A】用多项式造初始路径：第一次规划 / 目标变了 / 被强制要求
      if (flag_first_call || flag_polyInit || flag_force_polynomial || force_initial_from_global) // Initial path generated from a min-snap traj by order.
      {
        const bool force_poly = flag_force_polynomial;
        flag_first_call = false;
        flag_force_polynomial = false;
        force_initial_from_global = false;

        std::vector<Eigen::Vector3d> guide_points;
        if (!force_poly && sampleGlobalGuidePath(start_pt, ts, guide_points))
        {
          // 主初始路径直接沿全局参考轨迹采样，不再从起点拉直线到目标。
          RCLCPP_INFO(node_->get_logger(), "[rebo] event=initial_source mode=global_guide rid=%llu",
                      static_cast<unsigned long long>(diag_rid_));
          double zmin = 1e9, zmax = -1e9;
          for (const auto &pt : guide_points) { zmin = std::min(zmin, pt.z()); zmax = std::max(zmax, pt.z()); }
          RCLCPP_INFO(node_->get_logger(), "[z-source] global z=[%.2f,%.2f] points=%zu rid=%llu",
                      zmin, zmax, guide_points.size(), static_cast<unsigned long long>(diag_rid_));
          point_set = std::move(guide_points);
          start_end_derivatives = {start_vel, local_target_vel, start_acc,
                                   Eigen::Vector3d::Zero()};
        }
        else
        {
        if (!pp_.local_poly_fallback_)
        {
          continuous_failures_count_++;
          last_failure_ = ReplanFailure::GLOBAL_TRAJ_FAILED;
          return false;
        }
        RCLCPP_INFO(node_->get_logger(), "[rebo] event=initial_source mode=polynomial rid=%llu",
                    static_cast<unsigned long long>(diag_rid_));
        // gl_traj 是一条多项式轨迹，作为后续优化的“初始猜测”
        PolynomialTraj gl_traj;

        // 起点到目标的直线距离
        double dist = (start_pt - local_target_pt).norm();
        // 估算走完这段需要多少秒（按最大速度、最大加速度做梯形速度估计）
        double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist ? sqrt(dist / pp_.max_acc_) : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ + 2 * pp_.max_vel_ / pp_.max_acc_;

        // A1 普通情况：用一段五次多项式，直接从起点平滑连到目标
        if (!flag_randomPolyTraj)
        {
          // STEP 1：造“初始猜测”。用一个五次多项式从起点平滑连到局部目标。
          // 生成单段五次多项式：满足起点终点的位置/速度/加速度约束
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        // A2 兜底情况：连续失败多次后，插一个随机中间点，换一条不同的绕行路线
        else
        {
          // 构造一个水平方向单位向量（垂直于起点→目标方向）
          Eigen::Vector3d horizon_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
          // 随机只在水平面内偏移；z 不随机，交给统一 z 先验。
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizon_dir * 0.8 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989);
          const Eigen::Vector2d mid_xy = random_inserted_pt.head<2>();
          const Eigen::Vector2d start_xy = start_pt.head<2>();
          const Eigen::Vector2d target_xy = local_target_pt.head<2>();
          const double xy_len2 = (target_xy - start_xy).squaredNorm();
          const double ratio = xy_len2 > 1e-9
                                   ? std::clamp((mid_xy - start_xy).dot(target_xy - start_xy) / xy_len2, 0.0, 1.0)
                                   : 0.5;
          double random_z = start_pt.z() + ratio * (local_target_pt.z() - start_pt.z());
          if (global_reference_from_external_ && global_data_.global_duration_ > 1e-3)
          {
            double best_d = std::numeric_limits<double>::infinity();
            for (double t = 0.0; t <= global_data_.global_duration_; t += 0.05)
            {
              const Eigen::Vector3d gp = reference_to_world_ * global_data_.global_traj_.evaluate(t);
              const double d = (gp.head<2>() - mid_xy).squaredNorm();
              if (d < best_d) { best_d = d; random_z = gp.z(); }
            }
          }
          random_inserted_pt.z() = random_z;
          // 用 [起点, 随机中点, 目标] 三个点做 min-snap 多项式
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          // 两段各占一半时间
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        if (!(gl_traj.getTimeSum() > 1e-6))
        {
          continuous_failures_count_++;
          last_failure_ = ReplanFailure::PARAMETERIZE_FAILED;
          return false;
        }
        }

        // 下面把多项式“离散”成一串点（点距要合适，不能太稀）
        double t;
        bool flag_too_far;
        // 先放大 1.5 倍，进循环后逐步缩小，并检查相邻点距是否合格
        ts *= 1.5; // ts will be divided by 1.5 in the next
        do
        {
          ts /= 1.5;
          point_set.clear();
          flag_too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          // 按 ts 步长依次采样每个时刻的位置
          for (t = 0; t < time; t += ts)
          {
            Eigen::Vector3d pt = gl_traj.evaluate(t);
            // 若相邻两点距离 > 1.5 倍控制点间距，说明采样太稀 → 缩小 ts 重来
            if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
            {
              flag_too_far = true;
              break;
            }
            last_pt = pt;
            point_set.push_back(pt);
          }
        // 一直重试，直到点距合格、并且点数不少于 7 个
        } while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
        // 循环退出时 t 多走了一步，减回去，得到真正的最后一个时刻
        t -= ts;
        // 记录 4 个边界量：起点速度、终点速度、起点加速度、终点加速度
        start_end_derivatives.push_back(gl_traj.evaluateVel(0));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
        start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
        // 无外部全局引导时，线性 z 只作为初始猜测；
        //   后续 A* 仍可在 z 方向修正。
        applyLinearZReference(point_set, start_pt(2), local_target_pt(2));
        RCLCPP_INFO(node_->get_logger(), "[z-source] linear start=%.2f target=%.2f rid=%llu",
                    start_pt(2), local_target_pt(2), static_cast<unsigned long long>(diag_rid_));
        }
      }
      // 【情况 B】沿用上一条轨迹：保留已走过的部分，只把尾部接到新目标上
      else if (!pp_.reuse_previous_traj_)
      {
        force_initial_from_global = true;
        flag_regenerate = true;
        continue;
      }
      else // Initial path generated from previous trajectory.
      {
        RCLCPP_INFO(node_->get_logger(), "[rebo] event=initial_source mode=reuse rid=%llu",
                    static_cast<unsigned long long>(diag_rid_));

        double t;
        // 上一条轨迹已经执行了多少秒
        // 上一条轨迹已经执行了多少秒。必须在使用前判断“是否还有剩余段”：
        //   轨迹已经走完时 raw_t_cur >= duration，下面的采样循环一次都不会执行，
        //   segment_point 为空，后续 segment_point[size-2] / do-while 会越界或死循环。
        const double raw_t_cur = (node_->now() - local_data_.start_time_).seconds();
        if (!scan_planner::canReusePreviousTrajectory(raw_t_cur, local_data_.duration_))
        {
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                               "[rebo replan] event=previous_traj_exhausted t_cur=%.3f duration=%.3f; "
                               "regenerate from global guide rid=%llu",
                               raw_t_cur, local_data_.duration_,
                               static_cast<unsigned long long>(diag_rid_));
          force_initial_from_global = true;
          flag_regenerate = true;
          continue;
        }
        const double t_cur = std::clamp(raw_t_cur, 0.0, local_data_.duration_);

        // 把上一条轨迹“从当前位置往后”按弧长参数化（方便按固定间距重采样）
        vector<double> pseudo_arc_length;
        vector<Eigen::Vector3d> segment_point;
        pseudo_arc_length.push_back(0.0);
        // 沿着上一条轨迹往后采样
        for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
        {
          segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
          if (t > t_cur)
          {
            // 累加相邻点距离，得到弧长表
            pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
          }
        }
        // 同样把多走的一步退回来
        t -= ts;

        // 上一条轨迹末端到新局部目标的连接段：
        //   优先沿全局参考轨迹采样；只有拿不到有效全局段时才退回自由多项式。
        const Eigen::Vector3d tail_end = local_data_.position_traj_.evaluateDeBoorT(t);
        const double poly_time = (tail_end - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (poly_time > ts)
        {
          bool used_guide = false;
          std::vector<Eigen::Vector3d> guide_points;
          if (sampleGlobalGuidePath(tail_end, ts, guide_points))
          {
            for (size_t gi = 1; gi < guide_points.size(); ++gi)
            {
              if (pseudo_arc_length.empty())
                break;
              segment_point.push_back(guide_points[gi]);
              pseudo_arc_length.push_back(
                  (segment_point.back() - segment_point[segment_point.size() - 2]).norm() +
                  pseudo_arc_length.back());
            }
            used_guide = true;
            RCLCPP_DEBUG(node_->get_logger(),
                         "[diag] rid=%llu event=guide_connect mode=guide points=%zu t_target=%.3f",
                         static_cast<unsigned long long>(diag_rid_), guide_points.size(),
                         global_data_.last_progress_time_);
          }

          if (!used_guide)
          {
            // 没有可用的全局段：保留原有多项式兜底，保证速度/加速度连续
            PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(
                tail_end,
                local_data_.velocity_traj_.evaluateDeBoorT(t),
                local_data_.acceleration_traj_.evaluateDeBoorT(t),
                local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);
            for (double tt = ts; tt < poly_time; tt += ts)
            {
              if (pseudo_arc_length.empty())
              {
                RCLCPP_ERROR(node_->get_logger(), "pseudo_arc_length is empty; aborting replan");
                continuous_failures_count_++;
                return false;
              }
              segment_point.push_back(gl_traj.evaluate(tt));
              pseudo_arc_length.push_back(
                  (segment_point.back() - segment_point[segment_point.size() - 2]).norm() +
                  pseudo_arc_length.back());
            }
          }
        }

        // 下面把弧长表按“固定间距”重新采样，得到分布均匀的点集
        double sample_length = 0;
        // 目标点间距（先放大 1.5 倍，循环里再逐步缩小）
        double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
        size_t id = 0;
        // 重复采样，直到点数不少于 7 个
        //   加硬上限：异常输入（空弧长表、cps_dist 下溢）下不能无限缩小间距，
        //   否则会卡死 10ms 主循环。正常路径 5~8 次即可满足。
        constexpr int kMaxResampleIterations = 20;
        int resample_iterations = 0;
        do
        {
          // 每次把间距缩小一点，点会变多
          cps_dist /= 1.5;
          point_set.clear();
          sample_length = 0;
          id = 0;
          // 沿着弧长表，每隔 cps_dist 米取一个点
          while ((id <= pseudo_arc_length.size() - 2) && sample_length <= pseudo_arc_length.back())
          {
            // 找到当前长度落在哪两个采样点之间
            if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
            {
              // 在这两点之间按比例线性插值，得到一个均匀分布的点
              point_set.push_back((sample_length - pseudo_arc_length[id]) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id + 1] +
                                  (pseudo_arc_length[id + 1] - sample_length) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id]);
              sample_length += cps_dist;
            }
            else
              id++;
          }
          // 最后补上目标点本身
          point_set.push_back(local_target_pt);
          ++resample_iterations;
        } while (point_set.size() < 7 && resample_iterations < kMaxResampleIterations);
        if (point_set.size() < 7)
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "[rebo replan] event=resample_failed points=%zu iterations=%d rid=%llu",
                       point_set.size(), resample_iterations,
                       static_cast<unsigned long long>(diag_rid_));
          continuous_failures_count_++;
          last_failure_ = ReplanFailure::PARAMETERIZE_FAILED;
          return false;
        }

        // 边界导数：起点用当前轨迹的速度/加速度，终点速度用局部目标速度，加速度为 0
        start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        // 若初始路径异常长（超过规划视野 3 倍），说明接头失败了
        if (point_set.size() > pp_.planning_horizon_ / pp_.ctrl_pt_dist * 3) // The initial path is abnormally too long!
        {
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                               "[rebo replan] event=initial_path_too_long points=%zu rid=%llu; regenerate from global guide",
                               point_set.size(), static_cast<unsigned long long>(diag_rid_));
          // 重新生成时优先全局引导，不强制多项式
          force_initial_from_global = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    // STEP 2：只有多项式初始路径才使用线性 z 先验；
    //   全局引导/旧轨迹的 z 必须保留，否则楼梯高度会被抹平。


    // ctrl_pts：B 样条的控制点。优化器后面就是调整这几个点
    Eigen::MatrixXd ctrl_pts;
    // STEP 3：把上面那串点拟合（参数化）成一条 B 样条，得到“控制点” ctrl_pts。
    // B 样条是后续优化的载体：优化器只调整这些控制点。
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts,
                                          node_->get_logger());
    if (ctrl_pts.size() == 0)
    {
      continuous_failures_count_++;
      last_failure_ = ReplanFailure::PARAMETERIZE_FAILED;
      return false;
    }

    // a_star_paths：每个碰撞段对应的 A* 绕行路线（只用来确定“往哪边推”）
    vector<vector<Eigen::Vector3d>> a_star_paths;
    // STEP 4：检查哪些控制点落在障碍里，对每个碰撞段跑一次 A*，
    // 算出“该往哪个方向把控制点顶出去”。返回的 a_star_paths 只用于指示方向。
    a_star_paths = bspline_optimizer_rebound_->initControlPoints(ctrl_pts, true);

    // 记录“准备初始路径”阶段的耗时
    t_init = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

    // 把初始路径和 A* 路线画到 RViz，方便观察
    static int vis_id = 0;
    visualization_->displayInitPathList(point_set, 0.2, 0);
    visualization_->displayAStarList(a_star_paths, vis_id);

    // 重置计时器，开始统计优化阶段耗时
    t_start = std::chrono::steady_clock::now();

    /*** STEP 2: OPTIMIZE ***/
    // STEP 5：后端优化（L-BFGS）。同时优化平滑度、避障、速度/加速度限制。
    // flag_step_1_success = 优化是否收敛成功。
    bool flag_step_1_success = bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
    RCLCPP_DEBUG(node_->get_logger(), "[diag] rid=%llu stage=opt event=step1 ok=%d t_init=%.3f",
                static_cast<unsigned long long>(diag_rid_), static_cast<int>(flag_step_1_success), t_init);
    if (!flag_step_1_success)
    {
      // visualization_->displayOptimalList( ctrl_pts, vis_id );
      continuous_failures_count_++;
      last_failure_ = bspline_optimizer_rebound_->lastFailureReason();
      if (last_failure_ == ReplanFailure::NONE)
        last_failure_ = ReplanFailure::OPTIMIZE_FAILED;
      if (failure_debug_enable_)
        publishFailureDebug(bspline_optimizer_rebound_->lastFailureDebug());
      return false;
    }
    //visualization_->displayOptimalList( ctrl_pts, vis_id );

    t_opt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    t_start = std::chrono::steady_clock::now();

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    // 用控制点构造一条三次 B 样条——这就是候选轨迹
    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setLogger(node_->get_logger());
    // STEP 6：可行性检查。把物理限制告诉轨迹，然后看它有没有超速/超加速度。
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

    // 【verify-cde0efd / verify-cf41b32】记录本轮回合是否真的走进了 refine 路径。
    //   这两条反事实日志只在 refineTrajAlgo 内部打印；若整轮没有进入 refine
    //   （即轨迹本来就满足静态可行性），它们一条都不会出现。为了让"跑了但
    //   未触发"与"代码没跑"可区分，这里在结束时补一条汇总：
    //     refine_path_entered=0 → 本次规划未进入 refine，两个缺陷都不会被触发
    //     refine_path_entered=1 → 已进入 refine，请看 [verify-cde0efd]/[verify-cf41b32]
    bool refine_path_entered = false;
    // ratio：超限倍数（下面 checkFeasibility 会填出具体值）
    double ratio;
    bool flag_step_2_success = true;
    // checkFeasibility 返回 false 表示超限了；ratio 告诉我们超了几倍。
    if (!pos.checkFeasibility(ratio, false))
    {
      RCLCPP_WARN(node_->get_logger(),
                  "[diag] rid=%llu stage=feas event=static_infeasible ratio=%.3f v_lim=%.2f a_lim=%.2f tol=%.2f",
                  static_cast<unsigned long long>(diag_rid_), ratio, pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

      // 【P21】时间拉长有上限。ratio 过大说明几何路径本身不可执行，
      //   无限拉长只会得到“永远追不上”的慢轨迹，直接拒绝让 FSM 重试。
      if (pp_.max_time_stretch_ > 0.0 && ratio > pp_.max_time_stretch_)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "[diag] rid=%llu stage=feas event=stretch_rejected ratio=%.3f max=%.2f",
                    static_cast<unsigned long long>(diag_rid_), ratio, pp_.max_time_stretch_);
        last_failure_ = ReplanFailure::DYNAMIC_INFEASIBLE;
        continuous_failures_count_++;
        return false;
      }

      // 时间拉长后重新拟合出的控制点
      Eigen::MatrixXd optimal_control_points;
      // 超限就“重新分配时间”：把整条轨迹的时间拉长 ratio 倍（走慢一点），
      // 再做一次小优化，让它既不超限、又尽量贴近原来那条轨迹。
      refine_path_entered = true;
      flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
      // 细化成功 → 用细化后的轨迹替换原来的
      if (flag_step_2_success)
      {
        pos = UniformBspline(optimal_control_points, 3, ts);
        pos.setLogger(node_->get_logger());
        // 【A1】refine 已经把 ts 拉长；外层 ctrl_pts 必须同步成 refine 的控制点，
        //   否则后续 z 修复会在“另一条曲线”的把手上下针。
        //   （修复函数内部也会从 pos 取控制点，这里是双保险 + 保持外层变量有意义。）
        ctrl_pts = optimal_control_points;
        // 【P21】细化后的起点必须仍然贴着规划起点，否则控制器会长期 t_proj=0
        const double head_err = (pos.evaluateDeBoorT(0.0).head<2>() - start_pt.head<2>()).norm();
        if (pp_.max_head_mismatch_ > 0.0 && head_err > pp_.max_head_mismatch_)
        {
          RCLCPP_WARN(node_->get_logger(),
                      "[diag] rid=%llu stage=feas event=head_mismatch err=%.2fm max=%.2f",
                      static_cast<unsigned long long>(diag_rid_), head_err, pp_.max_head_mismatch_);
          last_failure_ = ReplanFailure::REFINE_UNSAFE;
          continuous_failures_count_++;
          return false;
        }
      }
    }

    // 细化失败，或者轨迹仍然超速/超加速度 → 这条轨迹不安全
    if (!flag_step_2_success || !checkDynamicFeasibility(pos))
    {
      RCLCPP_WARN(node_->get_logger(),
                  "[diag] rid=%llu stage=feas event=%s ratio=%.3f v_lim=%.2f a_lim=%.2f tol=%.2f",
                  static_cast<unsigned long long>(diag_rid_),
                  flag_step_2_success ? "dynamic_infeasible" : "refine_unsafe",
                  ratio, pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    last_failure_ = flag_step_2_success ? ReplanFailure::DYNAMIC_INFEASIBLE : ReplanFailure::REFINE_UNSAFE;
      RCLCPP_WARN(node_->get_logger(),
                  "[diag] rid=%llu stage=feas event=refine_unpublish reason=%s",
                  static_cast<unsigned long long>(diag_rid_), replanFailureToString(last_failure_));
      continuous_failures_count_++;
      return false;
    }

    // 记录“细化”阶段耗时
    t_refine = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

    // 【A1】z 安全校验与局部修复。控制点从 pos 内部取（见函数实现），
    //   因此无论 refine 是否改变了控制点，修复都作用在“刚刚被检查的那条曲线”上。
    ReplanFailure repair_result = ReplanFailure::NONE;
    if (pp_.final_z_check_enable_)
      repair_result = validateAndRepairFinalZ(pos, ts);
    if (repair_result != ReplanFailure::NONE)
    {
      last_failure_ = repair_result;
      continuous_failures_count_++;
      return false;
    }
    // 修复可能改了 z；把外层控制点同步成最终曲线，避免后续读者拿到旧值。
    ctrl_pts = pos.getControlPoint();

    // 【P21】最终轨迹头部必须贴着规划起点。
    //   放在所有修改（refine + z 修复）之后，避免“检查完又被改”。
    {
      const double head_err = (pos.evaluateDeBoorT(0.0).head<2>() - start_pt.head<2>()).norm();
      if (pp_.max_head_mismatch_ > 0.0 && head_err > pp_.max_head_mismatch_)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "[diag] rid=%llu stage=feas event=final_head_mismatch err=%.2fm max=%.2f",
                    static_cast<unsigned long long>(diag_rid_), head_err, pp_.max_head_mismatch_);
        last_failure_ = ReplanFailure::REFINE_UNSAFE;
        continuous_failures_count_++;
        return false;
      }
    }

    if (!checkDynamicFeasibility(pos))
    {
      RCLCPP_WARN(node_->get_logger(), "[z-final] rid=%llu event=dynamic_infeasible_after_repair",
                  static_cast<unsigned long long>(diag_rid_));
      last_failure_ = ReplanFailure::DYNAMIC_INFEASIBLE;
      continuous_failures_count_++;
      return false;
    }

    // save planned results
    // 全部通过：把这条轨迹记录到 local_data_，本轮规划成功。
    // 全部检查通过：把最终轨迹写入 local_data_，随后会被发布执行
    updateTrajInfo(pos, node_->now());

    // 打印三个阶段的总耗时
    RCLCPP_DEBUG(node_->get_logger(),
                "[diag] rid=%llu stage=opt event=total t_init=%.3f t_opt=%.3f t_refine=%.3f total=%.3f",
                static_cast<unsigned long long>(diag_rid_), t_init, t_opt, t_refine, t_init + t_opt + t_refine);

    // 【verify 汇总】本轮是否进入过 refine 路径。
    //   refine_path_entered=0 说明轨迹本来就满足静态可行性，
    //   cde0efd（lengthenTime）与 cf41b32（refine 重试）都不可能被触发；
    //   =1 时才需去看对应的 [verify-*] 明细日志。
    RCLCPP_WARN(node_->get_logger(),
                 "[verify-summary] rid=%llu refine_path_entered=%d ratio=%.3f",
                 static_cast<unsigned long long>(diag_rid_),
                 static_cast<int>(refine_path_entered), ratio);

    // success. YoY
    // 规划成功，把连续失败计数清零
    continuous_failures_count_ = 0;
    // 返回成功
    return true;
  }

  // 【A1】最终轨迹的 z 安全校验与局部修复。
  //   检查：z 连续性（单个采样步 >0.20 m）、坡度（|dz|/ds >0.70）、三维膨胀占据。
  //   修复：只改“最近控制点”的 z（邻点平均 / 上下找净空），最多 3 次。
  //   关键：控制点每轮都从 pos.getControlPoint() 重新取，
  //         所以“检查的曲线”和“修改的把手”永远是同一条，
  //         不受 refine（ts/控制点都变了）或外层 ctrl_pts 的影响。
  ReplanFailure SCANPlannerManager::validateAndRepairFinalZ(UniformBspline &pos, double ts)
  {
    if (!grid_map_)
      return ReplanFailure::REFINE_UNSAFE;
    constexpr double kMaxZSlope = 0.70;   // ~35 deg
    constexpr double kZStepLimit = 0.20;  // 单个采样步长内的 z 跳变上限
    const int max_repair = std::max(1, pp_.z_repair_max_rounds_);  // 默认 5，可配
    constexpr int kMaxSpan = 3;           // 候选索引逐级扩到 bad_cp ± 3
    constexpr int kMaxFreeZSteps = 40;    // “上下自由 z”候选的搜索格数
    const double dt = 0.05;

    // 曲线在 t 处的前进方向（占据查询需要朝向）。
    auto yawOn = [&](UniformBspline &traj, double t, double tm, double tmp) {
      const Eigen::Vector3d p0 = traj.evaluateDeBoorT(std::max(tm, t - dt));
      const Eigen::Vector3d p1 = traj.evaluateDeBoorT(std::min(tmp, t + dt));
      return std::atan2(p1.y() - p0.y(), p1.x() - p0.x());
    };

    // 在 [lo, hi] 窗口内计算“归一化违规度”：≤1 安全；occupancy 记 2.0。
    // 窗口可能是“坏点窗口”，也可能是“坏点窗口 ∪ 候选控制点影响区间”（并集）。
    auto localScore = [&](UniformBspline &traj, double lo, double hi, double &max_step,
                          double &max_slope) {
      double tm = 0.0, tmp = 0.0;
      traj.getTimeSpan(tm, tmp);
      lo = std::max(lo, tm);
      hi = std::min(hi, tmp);
      max_step = 0.0;
      max_slope = 0.0;
      if (hi <= lo + 1e-9)
        return 0.0;
      // 正常窗口按 0.05 s 采样；极短窗口（ts 很小）至少取 4 个点
      const double step = std::min(dt, std::max(1e-3, (hi - lo) / 4.0));
      bool occupied = false;
      for (double t = lo + step; t <= hi + 1e-9; t += step)
      {
        const double tc = std::min(t, hi);
        const Eigen::Vector3d p = traj.evaluateDeBoorT(tc);
        const Eigen::Vector3d q = traj.evaluateDeBoorT(std::max(lo, tc - step));
        const double dz = std::abs(p.z() - q.z());
        const double dxy = std::hypot(p.x() - q.x(), p.y() - q.y());
        max_step = std::max(max_step, dz);
        if (dxy > 0.05)
          max_slope = std::max(max_slope, dz / dxy);
        if (grid_map_->getInflateOccupancy(p, yawOn(traj, tc, tm, tmp)))
          occupied = true;
      }
      return std::max({max_step / kZStepLimit, max_slope / kMaxZSlope,
                       occupied ? 2.0 : 0.0});
    };

    for (int attempt = 0; attempt <= max_repair; ++attempt)
    {
      // 每轮都从“当前这条曲线”取控制点（A1 的核心）
      Eigen::MatrixXd repair_pts = pos.getControlPoint();
      if (repair_pts.cols() < 4)
        return ReplanFailure::REFINE_UNSAFE;
      double tm = 0.0, tmp = 0.0;
      pos.getTimeSpan(tm, tmp);
      std::string reason;
      int bad_cp = -1;
      double bad_t = 0.0, metric = 0.0;
      Eigen::Vector3d bad_pos = Eigen::Vector3d::Zero();
      double prev_z = pos.evaluateDeBoorT(tm).z();
      for (double t = tm + dt; t <= tmp; t += dt)
      {
        const Eigen::Vector3d p = pos.evaluateDeBoorT(t);
        const double dz = std::abs(p.z() - prev_z);
        const double dxy = std::hypot(p.x() - pos.evaluateDeBoorT(std::max(tm, t - dt)).x(),
                                      p.y() - pos.evaluateDeBoorT(std::max(tm, t - dt)).y());
        if (dz > kZStepLimit) { reason = "continuity"; metric = dz; bad_t = t; bad_pos = p; break; }
        // 低速时 dxy 很小，dz/dxy 会被数值噪声放大；只在水平位移足够时检查坡度。
        if (dxy > 0.05 && dz / dxy > kMaxZSlope)
        { reason = "slope"; metric = dz / dxy; bad_t = t; bad_pos = p; break; }
        if (grid_map_->getInflateOccupancy(p, yawOn(pos, t, tm, tmp)))
        { reason = "occupancy"; bad_t = t; bad_pos = p; break; }
        prev_z = p.z();
      }
      if (reason.empty())
        return ReplanFailure::NONE;

      // 找“当前曲线”上最近的控制点
      double best_d = std::numeric_limits<double>::infinity();
      for (int j = 1; j + 1 < static_cast<int>(repair_pts.cols()); ++j)
      {
        const double d = (repair_pts.col(j) - bad_pos).squaredNorm();
        if (d < best_d) { best_d = d; bad_cp = j; }
      }
      const double bad_lo = std::max(tm, bad_t - 4.0 * ts);
      const double bad_hi = std::min(tmp, bad_t + 4.0 * ts);
      double base_step = 0.0, base_slope = 0.0;
      const double base_bad = localScore(pos, bad_lo, bad_hi, base_step, base_slope);
      RCLCPP_WARN(node_->get_logger(),
                  "[z-final] rid=%llu event=unsafe reason=%s t=%.2f metric=%.2f pos=(%.2f,%.2f,%.2f) cp=%d base=%.2f attempt=%d",
                  static_cast<unsigned long long>(diag_rid_), reason.c_str(), bad_t, metric,
                  bad_pos.x(), bad_pos.y(), bad_pos.z(), bad_cp, base_bad, attempt);
      if (bad_cp < 0 || attempt == max_repair)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "[z-final] rid=%llu event=repair_stuck cause=%s reason=%s cp=%d base=%.2f attempt=%d max_rounds=%d",
                    static_cast<unsigned long long>(diag_rid_),
                    bad_cp < 0 ? "no_cp" : "attempt_limit", reason.c_str(), bad_cp, base_bad,
                    attempt, max_repair);
        return ReplanFailure::Z_REPAIR_STUCK;
      }

      // ---- ④ 候选搜索：逐级扩窗 {0} → {±1} → {±2} → {±3}，
      //      每个索引尝试 {邻居平均, min, max, 上下自由 z}；
      //      评分用“坏点窗口 ∪ 候选影响区间”的并集窗口 ----
      const int cols = static_cast<int>(repair_pts.cols());
      const double yaw_bad = yawOn(pos, bad_t, tm, tmp);
      int evaluated = 0;
      int best_idx = -1;
      Eigen::MatrixXd best_pts;  // 胜出候选的完整控制点（单点/斜坡统一处理）
      double best_delta = 0.0;
      double best_base = 0.0;
      double best_score = 0.0;
      const char *best_kind = "none";
      int best_ring = -1;
      std::vector<std::pair<int, double>> seen;  // 去重：同一 (idx, z) 只试一次

      auto tryValue = [&](int idx, double z, const char *kind, int ring) {
        if (idx < 1 || idx + 1 >= cols)
          return;
        if (!std::isfinite(z) || std::abs(z - repair_pts(2, idx)) < 1e-6)
          return;
        for (const auto &s : seen)
          if (s.first == idx && std::abs(s.second - z) < 1e-6)
            return;
        seen.emplace_back(idx, z);

        // 候选影响区间：三次均匀 B 样条中 P_idx 只影响 [(idx-3)ts, (idx+1)ts]
        const double cp_lo = std::max(tm, (idx - 3) * ts);
        const double cp_hi = std::min(tmp, (idx + 1) * ts);
        const double lo = std::min(bad_lo, cp_lo);
        const double hi = std::max(bad_hi, cp_hi);
        if (hi <= lo + 1e-9)
          return;

        // 基线必须在“同一个并集窗口”上算，否则远点候选会被误判为无改善
        double cb_step = 0.0, cb_slope = 0.0;
        const double base = localScore(pos, lo, hi, cb_step, cb_slope);

        Eigen::MatrixXd trial = repair_pts;
        trial(2, idx) = z;
        UniformBspline trial_traj(trial, 3, ts);
        trial_traj.setLogger(node_->get_logger());
        double s_step = 0.0, s_slope = 0.0;
        const double score = localScore(trial_traj, lo, hi, s_step, s_slope);
        const double delta = base - score;
        ++evaluated;
        if (diag_verbose_)
          RCLCPP_INFO(node_->get_logger(),
                      "[z-final] rid=%llu event=candidate ring=%d idx=%d z=%.3f kind=%s "
                      "score=%.2f base=%.2f delta=%.2f step=%.2f slope=%.2f",
                      static_cast<unsigned long long>(diag_rid_), ring, idx, z, kind, score,
                      base, delta, s_step, s_slope);
        if (delta > 1e-3 &&
            (delta > best_delta + 1e-9 ||
             (std::abs(delta - best_delta) <= 1e-9 && ring < best_ring)))
        {
          best_delta = delta;
          best_idx = idx;
          best_pts = trial;
          best_base = base;
          best_score = score;
          best_kind = kind;
          best_ring = ring;
        }
      };

      for (int ring = 0; ring <= kMaxSpan && best_idx < 0; ++ring)
      {
        for (int di = 0; di < (ring == 0 ? 1 : 2); ++di)
        {
          const int d = (ring == 0) ? 0 : (di == 0 ? -ring : ring);
          const int idx = bad_cp + d;
          if (idx < 1 || idx + 1 >= cols)
            continue;
          const double z_left = repair_pts(2, idx - 1);
          const double z_right = repair_pts(2, idx + 1);
          tryValue(idx, 0.5 * (z_left + z_right), "neighbor_avg", ring);
          tryValue(idx, std::min(z_left, z_right), "neighbor_min", ring);
          tryValue(idx, std::max(z_left, z_right), "neighbor_max", ring);
          for (double dir : {1.0, -1.0})
          {
            for (int k = 1; k <= kMaxFreeZSteps; ++k)
            {
              const Eigen::Vector3d cand =
                  repair_pts.col(idx) + Eigen::Vector3d(0, 0, dir * k * grid_map_->getResolution());
              if (grid_map_->getInflateOccupancy(cand, yaw_bad) == 0)
              {
                tryValue(idx, cand.z(), dir > 0 ? "free_z_up" : "free_z_down", ring);
                break;
              }
            }
          }
        }
      }

      // ---- 单点候选都失败后，再试“多控制点斜坡” ----
      //   把 [bad_cp-K, bad_cp+K] 的 z 替换为两端点之间的线性插值（端点不动）。
      //   K=1 退化成 neighbor_avg（已试过），所以从 K=2 开始；K=3 覆盖更宽的台阶。
      auto tryRamp = [&](int center, int K) {
        const int lo_idx = center - K;
        const int hi_idx = center + K;
        if (lo_idx < 1 || hi_idx >= cols - 1)
          return;
        const double z_lo = repair_pts(2, lo_idx);
        const double z_hi = repair_pts(2, hi_idx);
        Eigen::MatrixXd trial = repair_pts;
        bool changed = false;
        for (int i = lo_idx + 1; i < hi_idx; ++i)
        {
          const double f =
              static_cast<double>(i - lo_idx) / static_cast<double>(hi_idx - lo_idx);
          const double z = z_lo + (z_hi - z_lo) * f;
          if (std::abs(z - trial(2, i)) > 1e-6)
            changed = true;
          trial(2, i) = z;
        }
        if (!changed)
          return;

        // 斜坡影响区间 = 窗口内所有控制点影响区间的并集
        const double cp_lo = std::max(tm, (lo_idx - 3) * ts);
        const double cp_hi = std::min(tmp, (hi_idx + 1) * ts);
        const double lo = std::min(bad_lo, cp_lo);
        const double hi = std::max(bad_hi, cp_hi);
        if (hi <= lo + 1e-9)
          return;

        double cb_step = 0.0, cb_slope = 0.0;
        const double base = localScore(pos, lo, hi, cb_step, cb_slope);
        UniformBspline trial_traj(trial, 3, ts);
        trial_traj.setLogger(node_->get_logger());
        double s_step = 0.0, s_slope = 0.0;
        const double score = localScore(trial_traj, lo, hi, s_step, s_slope);
        const double delta = base - score;
        ++evaluated;
        const char *kind = (K == 2) ? "ramp_k2" : (K == 3 ? "ramp_k3" : "ramp");
        if (diag_verbose_)
          RCLCPP_INFO(node_->get_logger(),
                      "[z-final] rid=%llu event=candidate kind=%s idx=%d..%d "
                      "score=%.2f base=%.2f delta=%.2f step=%.2f slope=%.2f",
                      static_cast<unsigned long long>(diag_rid_), kind, lo_idx, hi_idx, score,
                      base, delta, s_step, s_slope);
        if (delta > 1e-3 && delta > best_delta + 1e-9)
        {
          best_delta = delta;
          best_idx = center;
          best_pts = trial;
          best_base = base;
          best_score = score;
          best_kind = kind;
          best_ring = -1;
        }
      };
      if (best_idx < 0)
      {
        // 台阶可能不在 bad_cp 正上方：在附近 ±2 个控制点里找“中心”，
        // 先试 K=2（改 3 个点），都不行再试 K=3（改 5 个点）。
        for (int K : {2, 3})
        {
          for (int center = bad_cp - 2; center <= bad_cp + 2; ++center)
            tryRamp(center, K);
          if (best_idx >= 0)
            break;  // 先小后大：K=2 能改善就不再用 K=3
        }
      }

      if (best_idx < 0)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "[z-final] rid=%llu event=repair_stuck cause=local_min reason=%s cp=%d "
                    "base=%.2f cands=%d max_span=%d attempt=%d",
                    static_cast<unsigned long long>(diag_rid_), reason.c_str(), bad_cp,
                    base_bad, evaluated, kMaxSpan, attempt);
        return ReplanFailure::Z_REPAIR_STUCK;
      }
      const double old_z = repair_pts(2, best_idx);
      repair_pts = best_pts;
      const double new_z = repair_pts(2, best_idx);
      pos = UniformBspline(repair_pts, 3, ts);
      pos.setLogger(node_->get_logger());
      pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
      RCLCPP_WARN(node_->get_logger(),
                  "[z-final] rid=%llu event=repair reason=%s cp=%d ring=%d old_z=%.3f "
                  "new_z=%.3f z_delta=%.3f score_delta=%.3f kind=%s base=%.2f now=%.2f attempt=%d",
                  static_cast<unsigned long long>(diag_rid_), reason.c_str(), best_idx,
                  best_ring, old_z, new_z, new_z - old_z, best_delta, best_kind, best_base,
                  best_score, attempt);
    }
    return ReplanFailure::Z_REPAIR_STUCK;
  }

  // 紧急停止：生成一条“所有控制点都在 stop_pos”的静止 B 样条，
  // 相当于让机器人立刻刹住不动。
  bool SCANPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    // 造 6 个控制点（三次 B 样条至少需要 4 个，这里给 6 个）
    Eigen::MatrixXd control_points(3, 6);
    // 把 6 个控制点全部放在停止位置 → 曲线退化成“待在原地不动”
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    // 把这条静止轨迹记录进 local_data_（这样控制器会立刻刹停）
    UniformBspline stop_traj(control_points, 3, 1.0);
    stop_traj.setLogger(node_->get_logger());
    updateTrajInfo(stop_traj, node_->now());

    return true;
  }

  // 【P22】低速后撤：直线连接 start→target，固定时长（默认 3 s，必要时拉长）。
  //   不经过 A*、L-BFGS、checkFeasibility，避免 0.35 m 短轨迹被 ratio≈2.9 判死。
  // 【A2】首三点全部放在 start、末三点全部放在 target：
  //   三次 B 样条的端点 = 前/后三点的加权平均，只有这样才能让
  //   C(0)=start、C(T)=target；同时 C'(0)=C'(T)=0，起步/停车速度为零。
  bool SCANPlannerManager::EscapeBackup(const Eigen::Vector3d &start,
                                        const Eigen::Vector3d &target,
                                        double duration)
  {
    constexpr int kPts = 8;   // 三次 B 样条，8 个控制点
    constexpr int kOrder = 3;
    const double d = (target - start).norm();

    Eigen::MatrixXd control_points(3, kPts);
    for (int i = 0; i < kPts; ++i)
    {
      if (i <= 2)
        control_points.col(i) = start;
      else if (i >= 5)
        control_points.col(i) = target;
      else
      {
        // 中间两点按 1/3、2/3 放：三段非零速度差相等（各 d/3），
        // 比 3/7、4/7 的峰值速度/加速度更小，曲线更平顺。
        const double ratio = double(i - 2) / 3.0;  // i=3 -> 1/3, i=4 -> 2/3
        control_points.col(i) = start + ratio * (target - start);
      }
    }

    // 原始时长对应的 ts（至少 0.05）
    double ts = std::max(0.05, duration / double(kPts - kOrder));

    // 【A2】用“单位时间尺度”的参考曲线实测峰值，再反推需要的 ts：
    //   v(ts) = v_ref / ts，a(ts) = a_ref / ts^2
    // 比用导数控制点凸包上界更精确，避免把后撤拖得过慢；
    // 仍留 10% 裕量，确保最终曲线不超过 pp_.max_vel_ / pp_.max_acc_。
    double v_ref = 0.0, a_ref = 0.0;
    {
      UniformBspline shape(control_points, 3, 1.0);
      shape.setLogger(node_->get_logger());
      UniformBspline vel = shape.getDerivative();
      UniformBspline acc = vel.getDerivative();
      const double t_end = shape.getTimeSum();
      for (double t = 0.0; t <= t_end + 1e-9; t += 0.01)
      {
        const double tc = std::min(t, t_end);
        v_ref = std::max(v_ref, vel.evaluateDeBoorT(tc).norm());
        a_ref = std::max(a_ref, acc.evaluateDeBoorT(tc).norm());
      }
    }
    if (pp_.max_vel_ > 1e-3)
      ts = std::max(ts, v_ref / (0.9 * pp_.max_vel_));
    if (pp_.max_acc_ > 1e-3)
      ts = std::max(ts, std::sqrt(a_ref / (0.9 * pp_.max_acc_)));
    ts = std::max(ts, 0.05);

    // 直接写入 local_data_，随后由 FSM 发布；控制器只跟踪，不再做规划检查
    UniformBspline backup_traj(control_points, 3, ts);
    backup_traj.setLogger(node_->get_logger());
    updateTrajInfo(backup_traj, node_->now());
    RCLCPP_INFO(node_->get_logger(),
                "[escape] d=%.2fm duration=%.2fs ts=%.3f v_peak=%.2f a_peak=%.2f "
                "limits=(%.2f,%.2f)",
                d, backup_traj.getTimeSum(), ts, v_ref / ts,
                a_ref / (ts * ts), pp_.max_vel_, pp_.max_acc_);
    return true;
  }

  // 对全局参考点列做预算内保形重采样。
  //   在长段插点之后、minSnapTraj 之前调用；短路径/关闭时原样返回。
  bool SCANPlannerManager::resampleGlobalPath(std::vector<Eigen::Vector3d> &points,
                                              const char *source)
  {
    // spline 是 O(N) 的，点数预算只用于保护 min-jerk 的稠密矩阵求解；
    //   样条模式保留全部点，几何信息不丢。
    if (global_traj_use_spline_)
    {
      RCLCPP_DEBUG(node_->get_logger(),
                   "[GlobalTraj] event=path_resample_skipped type=spline source=%s points=%zu",
                   source, points.size());
      return true;
    }
    if (pp_.global_path_max_points_ <= 0 ||
        points.size() <= static_cast<std::size_t>(pp_.global_path_max_points_))
      return true;

    const std::size_t raw = points.size();
    std::vector<Eigen::Vector3d> simplified;
    double used_tolerance = 0.0;
    if (!resampleGlobalReferenceWaypoints(
            points,
            static_cast<std::size_t>(pp_.global_path_max_points_),
            static_cast<std::size_t>(pp_.global_path_min_segments_),
            pp_.global_path_simplify_deviation_,
            simplified, &used_tolerance))
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "[GlobalTraj] event=path_resample_failed source=%s raw=%zu",
                   source, raw);
      return false;
    }

    points.swap(simplified);
    RCLCPP_INFO(node_->get_logger(),
                "[GlobalTraj] event=path_resampled source=%s raw=%zu kept=%zu "
                "segments=%zu tol=%.2fm max_points=%d min_segments=%d",
                source, raw, points.size(),
                points.size() >= 2 ? points.size() - 1 : 0, used_tolerance,
                pp_.global_path_max_points_, pp_.global_path_min_segments_);
    return true;
  }

  // 用一串航点生成全局参考轨迹：
  // 太长的段会先加密打点，再按“距离/最大速度”估算各段耗时，最后用 min-snap 多项式连接。
  bool SCANPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {
    const auto build_t0 = std::chrono::steady_clock::now();
    global_reference_from_external_ = false;

    // generate global reference trajectory

    // 一个航点都没有 → 无法规划，直接失败
    if (waypoints.empty())
      return false;

    // 把“起点 + 所有航点”串成一条折线
    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);

    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
      points.push_back(waypoints[wp_i]);
    }

    // 先算出整条折线的总长度
    double total_len = 0;
    for (size_t i = 0; i < points.size() - 1; i++)
    {
      total_len += (points[i + 1] - points[i]).norm();
    }

    // insert intermediate points if too far
    // inter_points：插点之后的点列表（避免某一段太长导致多项式剧烈震荡）
    vector<Eigen::Vector3d> inter_points;
    // 插点阈值：取“总长的 1/8”和“4 米”中较大的那个
    double dist_thresh = max(total_len / 8, 4.0);

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      // 先放入本段的起点
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      // 这一段太长了 → 在中间均匀插入若干点
      if (dist > dist_thresh)
      {
        // 需要分成几段
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          // 用线性插值算出第 j 个中间点
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    // 最后补上终点
    inter_points.push_back(points.back());
    if (!resampleGlobalPath(inter_points, "waypoints"))
      return false;

    // for ( int i=0; i<inter_points.size(); i++ )
    // {
    //   cout << inter_points[i].transpose() << endl;
    // }

    // write position matrix
    // 把点集写成 3×N 矩阵（每一列是一个点的 xyz）
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    // 估算每一段需要多少时间：距离 ÷ 最大速度
    // 全局轨迹只是几何参考，用基准速度估时间；
    // 局部规划的地形限速不应把全局轨迹拉慢。
    const double nominal_vel = base_max_vel_ > 0.0 ? base_max_vel_ : pp_.max_vel_;
    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / nominal_vel;
    }

    // 首尾两段再多给一倍时间，让起步和刹车更平缓
    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    // 全局参考轨迹：polynomial（默认，min-jerk 分段五次多项式）
    // 或 spline（插值型三次样条，C²、过所有点、O(N) 构建）。
    //   spline 用 manager.global_traj_type 选择；灰度期默认 polynomial。
    GlobalTrajectory gl_traj;
    if (global_traj_use_spline_)
    {
      if (!gl_traj.buildSpline(inter_points, nominal_vel, global_traj_ramp_length_))
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "[GlobalTraj] event=spline_build_failed source=waypoints points=%zu",
                     inter_points.size());
        return false;
      }
    }
    else if (pos.cols() >= 3)
    {
      gl_traj.setPolynomial(
          PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time));
    }
    else if (pos.cols() == 2)
    {
      gl_traj.setPolynomial(PolynomialTraj::one_segment_traj_gen(
          start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc, time(0)));
    }
    else
    {
      return false;
    }

    // 存入 global_data_，作为后续“取局部目标”依据的全局参考轨迹
    auto time_now = node_->now();
    if (!(gl_traj.getTimeSum() > 1e-6))
    {
      RCLCPP_ERROR(node_->get_logger(), "[GlobalTraj] generated trajectory has non-positive duration");
      return false;
    }

    global_data_.setGlobalTraj(gl_traj, time_now);

    const double build_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - build_t0).count();
    const std::size_t used_points = inter_points.size();
    const std::size_t used_segments = used_points >= 2 ? used_points - 1 : 0;
    if (global_traj_use_spline_)
      RCLCPP_INFO(node_->get_logger(),
                  "[GlobalTraj] event=spline_built source=waypoints points=%zu spans=%zu "
                  "duration=%.2fs build_ms=%.2f chord_dev=%.3fm",
                  used_points, gl_traj.spanCount(), gl_traj.getTimeSum(),
                  gl_traj.buildMs(), gl_traj.maxChordDeviation());
    if (build_ms > 50.0)
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "[GlobalTraj] event=global_build_slow source=waypoints type=%s "
                           "points=%zu segments=%zu build_ms=%.1f",
                           gl_traj.typeName(), used_points, used_segments, build_ms);
    else
      RCLCPP_DEBUG(node_->get_logger(),
                   "[GlobalTraj] event=global_build source=waypoints type=%s points=%zu "
                   "segments=%zu build_ms=%.1f",
                   gl_traj.typeName(), used_points, used_segments, build_ms);

    return true;
  }

  // 用起点和终点直接生成全局参考轨迹（逻辑与上面类似）。
  bool SCANPlannerManager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                         const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {
    const auto build_t0 = std::chrono::steady_clock::now();
    global_reference_from_external_ = false;

    // generate global reference trajectory

    // 只有起点和终点两个点
    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    // 固定阈值：任何一段超过 4 米就插点
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());
    if (!resampleGlobalPath(inter_points, "goal"))
      return false;

    // write position matrix
    // 下面与 planGlobalTrajWaypoints 完全一样：写矩阵 → 估时间 → 生成多项式
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    // 全局轨迹只是几何参考，用基准速度估时间；
    // 局部规划的地形限速不应把全局轨迹拉慢。
    const double nominal_vel = base_max_vel_ > 0.0 ? base_max_vel_ : pp_.max_vel_;
    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / nominal_vel;
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    GlobalTrajectory gl_traj;
    if (global_traj_use_spline_)
    {
      if (!gl_traj.buildSpline(inter_points, nominal_vel, global_traj_ramp_length_))
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "[GlobalTraj] event=spline_build_failed source=goal points=%zu",
                     inter_points.size());
        return false;
      }
    }
    else if (pos.cols() >= 3)
    {
      gl_traj.setPolynomial(
          PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time));
    }
    else if (pos.cols() == 2)
    {
      gl_traj.setPolynomial(PolynomialTraj::one_segment_traj_gen(
          start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0)));
    }
    else
    {
      return false;
    }

    auto time_now = node_->now();
    if (!(gl_traj.getTimeSum() > 1e-6))
    {
      RCLCPP_ERROR(node_->get_logger(), "[GlobalTraj] generated trajectory has non-positive duration");
      return false;
    }

    global_data_.setGlobalTraj(gl_traj, time_now);

    const double build_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - build_t0).count();
    const std::size_t used_points = inter_points.size();
    const std::size_t used_segments = used_points >= 2 ? used_points - 1 : 0;
    if (global_traj_use_spline_)
      RCLCPP_INFO(node_->get_logger(),
                  "[GlobalTraj] event=spline_built source=goal points=%zu spans=%zu "
                  "duration=%.2fs build_ms=%.2f chord_dev=%.3fm",
                  used_points, gl_traj.spanCount(), gl_traj.getTimeSum(),
                  gl_traj.buildMs(), gl_traj.maxChordDeviation());
    if (build_ms > 50.0)
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "[GlobalTraj] event=global_build_slow source=goal type=%s "
                           "points=%zu segments=%zu build_ms=%.1f",
                           gl_traj.typeName(), used_points, used_segments, build_ms);
    else
      RCLCPP_DEBUG(node_->get_logger(),
                   "[GlobalTraj] event=global_build source=goal type=%s points=%zu "
                   "segments=%zu build_ms=%.1f",
                   gl_traj.typeName(), used_points, used_segments, build_ms);

    return true;
  }

  // “细化”步骤：先把时间拉长（reparamBspline），再以拉长后的轨迹为参考，
  // 做一次带“贴合项”的小优化，得到最终轨迹。
  bool SCANPlannerManager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
  {
    // t_inc：因为把时间拉长而多出来的秒数（要同步给全局时间）
    double t_inc;

    // 拉长时间后重新拟合出来的控制点
    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    // 第一步：把轨迹时间拉长 ratio 倍，并重新采样/拟合，得到新控制点
    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);
    RCLCPP_DEBUG(node_->get_logger(), "[diag] rid=%llu stage=feas event=refine ratio=%.3f ts=%.3f",
                static_cast<unsigned long long>(diag_rid_), ratio, ts);

    // 用新控制点重建轨迹对象
    traj = UniformBspline(ctrl_pts, 3, ts);
    traj.setLogger(node_->get_logger());

    // 第二步：把新轨迹按固定时间间隔采样成“参考点” ref_pts_
    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    // 先清空上一次的参考点
    bspline_optimizer_rebound_->ref_pts_.clear();
    // 每隔 t_step 秒取一个点，作为细化优化的“目标形状”
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_rebound_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    // 第三步：以这些参考点为目标，再优化一次（贴合 + 平滑 + 可行性）
    bool success = bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  // 把算好的轨迹写进 local_data_：开始时刻、时长、起点、位置样条，
  // 并顺手求出速度样条和加速度样条（对位置求导），轨迹编号 +1。
  void SCANPlannerManager::updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now)
  {
    // 记录开始时刻——控制器和状态机用它算“这条轨迹已经走了多久”
    local_data_.start_time_ = time_now;
    // 保存位置曲线
    local_data_.position_traj_ = position_traj;
    // 速度曲线 = 位置曲线求导
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    // 加速度曲线 = 速度曲线求导
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    // 记录起点位置
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    // 记录总时长
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    // 轨迹编号 +1（每次重规划都会变，方便区分是不是新轨迹）
    local_data_.traj_id_ += 1;
  }

  // 沿轨迹采样，逐个检查速度和加速度有没有超过物理限制（留一点容差）。
  // 任一处超限就返回 false，说明这条轨迹不能给机器人执行。
  bool SCANPlannerManager::checkDynamicFeasibility(UniformBspline position_traj)
  {
    // 由位置曲线求导，得到速度曲线和加速度曲线
    UniformBspline vel_traj = position_traj.getDerivative();
    UniformBspline acc_traj = vel_traj.getDerivative();
    // 轨迹总时长
    const double duration = position_traj.getTimeSum();
    // 采样间隔：限制在 0.01~0.05 秒之间（最多采 50 个点，够用又不慢）
    const double sample_dt = std::max(0.01, std::min(0.05, duration / 50.0));
    // 速度上限（物理限制 + 允许的容差）
    const double vel_limit = pp_.max_vel_ + pp_.vel_tolerance_;
    // 加速度上限（物理限制 + 允许的容差）
    const double acc_limit = pp_.max_acc_ + pp_.acc_tolerance_;
    // 【长期观测点】整条轨迹的峰值速度/加速度（event=peak）。
    //
    //   为什么长期保留：规划器不知道控制器/底盘的真实能力（closed_loop_controller.max_vx
    //   是独立参数，planning 侧从不读取）。本闸门（vel_limit）一旦比控制器上限宽，
    //   轨迹就会持续要求机器人做不到的速度 → 跟踪落后 → 轨迹时钟夹紧/重规划/看门狗。
    //   这条日志是唯一能把"轨迹要多快"和"底盘能多快"放在一起看的量具：
    //     现场排查时先看 over_nom —— 为 1 说明该轨迹峰值已超名义物理限制；
    //     真机标定时对比 peak_vel 与底盘实测可达速度，用来定 feasibility_tolerance。
    //
    //   实测基线（A2 档案 0.70/1.00，闸门 1.70/2.00；4 场景 40 条轨迹）：
    //     v_ratio 中位 1.03、最大 1.34；a_ratio 中位 0.69、最大 1.13；
    //     65% 的轨迹超出名义速度，但 0/40 触及闸门。即：本闸门当前是"哑弹"，
    //     真正持续发生的是"超出名义值 3~5%"，由控制器的 max_vx 钳位吸收。
    //
    //   本块只记录峰值，判定与返回值仍由下面原有循环负责（不改任何行为）。
    {
      double peak_vel = 0.0, peak_acc = 0.0;
      for (double t = 0.0; t < duration + 1e-6; t += sample_dt)
      {
        const double tc = std::min(t, duration);
        peak_vel = std::max(peak_vel, vel_traj.evaluateDeBoorT(tc).norm());
        peak_acc = std::max(peak_acc, acc_traj.evaluateDeBoorT(tc).norm());
      }
      const double v_ratio = pp_.max_vel_ > 1e-9 ? peak_vel / pp_.max_vel_ : 0.0;
      const double a_ratio = pp_.max_acc_ > 1e-9 ? peak_acc / pp_.max_acc_ : 0.0;
      RCLCPP_INFO(node_->get_logger(),
                  "[diag] rid=%llu stage=feas event=peak peak_vel=%.3f peak_acc=%.3f "
                  "v_nom=%.2f a_nom=%.2f v_lim=%.2f a_lim=%.2f "
                  "v_ratio=%.2f a_ratio=%.2f over_nom=%d over_lim=%d",
                  static_cast<unsigned long long>(diag_rid_), peak_vel, peak_acc,
                  pp_.max_vel_, pp_.max_acc_, vel_limit, acc_limit, v_ratio, a_ratio,
                  static_cast<int>(peak_vel > pp_.max_vel_ || peak_acc > pp_.max_acc_),
                  static_cast<int>(peak_vel > vel_limit || peak_acc > acc_limit));
    }

    // 从 0 到总时长，按固定间隔逐个时刻检查
    for (double t = 0.0; t < duration + 1e-6; t += sample_dt)
    {
      // 防止浮点误差让 t 略微超过总时长
      const double tc = std::min(t, duration);
      // 取该时刻的速度大小
      Eigen::Vector3d vel = vel_traj.evaluateDeBoorT(tc);
      // 超速 → 打印警告并判定这条轨迹不可行
      if (vel.norm() > vel_limit)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Dynamic feasibility failed: velocity at t=%.3f is %.3f > %.3f rid=%llu",
                    tc, vel.norm(), vel_limit, static_cast<unsigned long long>(diag_rid_));
        return false;
      }

      // 取该时刻的加速度大小
      Eigen::Vector3d acc = acc_traj.evaluateDeBoorT(tc);
      // 超加速度 → 同样判定不可行
      if (acc.norm() > acc_limit)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Dynamic feasibility failed: acceleration at t=%.3f is %.3f > %.3f rid=%llu",
                    tc, acc.norm(), acc_limit, static_cast<unsigned long long>(diag_rid_));
        return false;
      }
    }

    // 全程都没有超限 → 通过检查
    return true;
  }

  // 重新分配时间：把整条 B 样条的时间轴拉长 ratio 倍，然后重新采样点、重新拟合。
  // 效果：同样的空间路径，走得更慢，速度/加速度自然就降下来了。
  void SCANPlannerManager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    // 原来的总时长
    double time_origin = bspline.getTimeSum();
    // 段数 = 控制点数 - 3（三次 B 样条的固有关系）
    int seg_num = bspline.getControlPoint().cols() - 3;
    // double length = bspline.getLength(0.1);
    // int seg_num = ceil(length / pp_.ctrl_pt_dist);

    // 第一步：把时间轴整体拉长 ratio 倍
    bspline.lengthenTime(ratio);
    // 拉长后的新总时长
    double duration = bspline.getTimeSum();
    // 新的时间间隔 dt = 总时长 ÷ 段数
    dt = duration / double(seg_num);
    // 多出来的时间量（用于和全局时间轴对齐）
    time_inc = duration - time_origin;

    // 第二步：按新的时间间隔重新采样出一串点
    vector<Eigen::Vector3d> point_set;
    // 均匀取点
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
      point_set.push_back(bspline.evaluateDeBoorT(time));
    }
    // 第三步：用这些点重新拟合出新的控制点
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts,
                                          node_->get_logger());
  }

  // 以 goal 为圆心由近到远找一个"既站得住、又真的走得过去"的点。
  //
  // 两级判据，各解决一个不同的问题：
  //  1) 本地快速筛（standable）：自身与 8 邻居都空闲。
  //     "能站"不等于"不会被围死" —— 目标那格可能空着、但整圈被障碍包住
  //     （实测出现过 occ=0 而周边 7/8 被占）。
  //     这一步很便宜（每点约 9 次格子查询），用来把候选压到 1 个。
  //  2) 连通性验证（A*）：候选点必须能从 start 真正走过去。
  //     "站得住"也不等于"去得了" —— 目标可能在一片被封死的空腔里。
  //     这一步贵（实测单次中位 17 ms），所以**只对最终候选跑一次**，
  //     而不是对每个环上的点都跑（1681 个候选 × 17 ms 是不可接受的）。
  bool SCANPlannerManager::findNearestReachableGoal(const Eigen::Vector3d &start,
                                                    const Eigen::Vector3d &goal,
                                                    double max_radius,
                                                    Eigen::Vector3d &result)
  {
    if (!grid_map_)
      return false;

    // 【重要】目标不在当前滑动地图内时**不能**判定为"不可达"：
    //   滑动地图只有 10 m 见方且跟随机器人，刚收到远处目标时目标必然在图外
    //   （实测 occ=-1 inMap=0）。这时应当保持原目标，等机器人走近、地图覆盖到
    //   目标附近后，再由后续轮次重新判断。
    if (!grid_map_->isInMap(goal))
      return false;

    const double step = std::max(1e-3, grid_map_->getResolution());

    // 第一级：这个点站得住吗 —— 圆盘判据。
    //
    //   **不能**用 getInflateOccupancy(p, yaw)：它只沿「假定朝向」前后各探
    //   0.18 m 两个点，侧向完全不查。而降级点到站时的朝向是未知的，
    //   那个 yaw 只能拿 atan2(goal-start) 估计，与真实到站朝向无关。
    //   实测后果（goal_in_obstacle 场景）：目标在 0.4 m 半宽的柱心，
    //   挑选出的「最近可站点」落在距柱心 0.156 m 处（柱体内部），因为
    //   该点 ±0.18 m 恰好探到了柱体外。机器人最终开进柱子里。
    //   用圆盘判据作真值对比时，该判据的漏报率是 48%。
    //
    //   圆盘判据：以 p 为圆心、机体圆柱半径内所有格子都必须空闲。
    //   开销实测（2% 障碍、0.25 m 半径、首次命中即返回）：0.035 ms；
    //   最坏情况（目标被彻底围死、扫完 1681 个候选点）1.68 ms。
    //   按 1.23 s 的调用间隔算，占比 < 0.15%，可以忽略。
    // 半径必须取「双圆柱偏移」，**不是**圆柱半径：
    //   膨胀层本身就是按 double_cylinder_radius 生成的（rebuildInflationOffsets），
    //   所以单格 inflate==0 已经表示「该格 0.25m 内无原始障碍」。
    //   若这里再用圆柱半径扫一圈，等价于要求 2×半径 内无障碍 —— 双重膨胀。
    //   实测后果：go2w(半径0.277) 需要 0.954m 净空，1.0m 降级半径内找不到任何点，
    //   降级永远失败；a2 也被逼到 1.0m 边缘。
    //
    //   但也不能刚好取 offset：降级点会被 getLocalTarget() 用
    //   getInflateOccupancy(p, yaw) 复核，而那个判据探的是 p ± offset·axis
    //   两个点。若圆盘半径恰好等于 offset，探测点正好落在圆盘边界上，
    //   它所在格子中心可能在圆盘之外（最多差半个格子的对角 = step*√2/2），
    //   于是"我们没检查过的格子"被对方判定占据。
    //   实测（goal_in_obstacle / go2）：降级点本身 occAt=0，
    //   但后探测点 occR=1 → getLocalTarget 报 no_free_target 拒绝它，
    //   降级反复失败、机器人停在半路。
    //   所以圆盘半径要多留一个格子，确保 offset 处及其所在格子都被覆盖。
    const double disk_r =
        std::max(0.0, grid_map_->getDoubleCylinderOffset() + step);
    const int disk_steps = static_cast<int>(std::ceil(disk_r / step));
    const double disk_r2 = disk_r * disk_r;
    auto standable = [&](const Eigen::Vector3d &p) {
      if (!grid_map_->isInMap(p))
        return false;
      // 圆盘覆盖的所有格子都必须是确定的空闲(0)；-1(出图) 同样判不可用
      for (int i = -disk_steps; i <= disk_steps; ++i)
      {
        for (int j = -disk_steps; j <= disk_steps; ++j)
        {
          const double dx = i * step;
          const double dy = j * step;
          if (dx * dx + dy * dy > disk_r2)
            continue;
          Eigen::Vector3d q = p;
          q(0) += dx;
          q(1) += dy;
          // 必须「已观测且空闲」：未知格(从没被雷达看到)不算可站。
          //   实测教训：目标柱体只有朝向机器人的一侧被观测到，
          //   远侧仍是未知;若把未知当空闲,圆盘判据会放过柱体内部的点。
          if (!grid_map_->isKnownFree(q))
            return false;
        }
      }
      return true;
    };

    // 由近到远找出最近的"站得住"的点（先不验证连通性）。
    //   同心环的几何细节在 goal_degrade_utils.h（纯函数，有单测覆盖）。
    Eigen::Vector3d candidate;
    if (!findNearestAcceptedOnRings(goal, max_radius, step, start, standable, candidate))
      return false;

    // 第二级：从机器人当前位置能真正走到这个候选点吗。
    //   有 A* 就验证；没有（未注入）则退化为旧的纯几何行为，避免直接不可用。
    //
    //   【z 必须取同一平面】A* 的搜索面按"起点→终点连线"插值 z：
    //   若一端 z=0.50（机体中心）、另一端 z=0.00（地面目标），搜索面会斜着
    //   穿过地面膨胀层（obstacles_inflation_z_down=0.4），实测必然
    //   SEARCH_ERR(no path inside pool)。现有的 bspline_optimizer 调用者
    //   传的是轨迹控制点的 z，两端本来就同高，所以没暴露这个问题。
    //   这里统一成 goal 的 z：只关心水平连通性。
    if (bspline_optimizer_rebound_ && bspline_optimizer_rebound_->a_star_)
    {
      Eigen::Vector3d astar_start = start;
      Eigen::Vector3d astar_goal = candidate;
      astar_start(2) = goal(2);
      astar_goal(2) = goal(2);
      bspline_optimizer_rebound_->a_star_->setDiagContext(diag_rid_, 0, diag_verbose_);
      const ASTAR_RET ret =
          bspline_optimizer_rebound_->a_star_->AstarSearch(step, astar_start, astar_goal);
      if (ret != ASTAR_RET::SUCCESS)
      {
        // 两种可能，都退回"沿全局轨迹截断"的老路（功能降级，不崩溃）：
        //   · SEARCH_ERR：最近的可站点确实走不过去（典型：目标在一片被封死的空腔里）
        //   · INIT_ERR  ：候选点出了 A* 搜索池。池子以 (start+goal)/2 为中心、
        //     半宽 = pool*res/2 = ±4.0 m，因此 start 与 goal 相距超过约 6 m 时
        //     （4.0 - 降级半径）就会出池。滑动地图 10x10 m，目标刚进图时
        //     距离可能到 7 m，所以这个区间是真实存在的。
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "[degrade] event=not_connected rid=%llu candidate=(%.2f,%.2f) robot=(%.2f,%.2f) astar_ret=%d dist=%.2fm",
                             static_cast<unsigned long long>(diag_rid_),
                             candidate(0), candidate(1), start(0), start(1), static_cast<int>(ret),
                             (candidate - start).head<2>().norm());
        return false;
      }
    }

    result = candidate;
    return true;
  }

} // namespace scan_planner
