// ============================================================================
// 文件：src/bspline_optimizer.cpp —— 轨迹优化器的实现（最核心的算法文件）
//
// 【一分钟看懂它在干嘛】
//   给一条“会撞墙/有点抖”的初始轨迹，通过微调 B 样条的控制点，
//   让它变成一条“平滑、离障碍远、不超速”的好轨迹。
//
// 【怎么知道往哪调？——靠“梯度”】
//   代价函数对每个控制点求导，导数告诉我们“把控制点往哪个方向挪代价会变小”。
//   每个代价项（平滑/避障/可行性/贴合）都会贡献一份梯度，加权求和就是总方向。
//
// 【注意】优化只动 x、y；z 的梯度被清零（四足走平地，高度另行处理）。
//
// 【建议阅读顺序】
//   initControlPoints → calcSmoothnessCost → calcDistanceCostRebound
//   → calcFeasibilityCost → combineCostRebound → rebound_optimize
// ============================================================================
#include "bspline_opt/bspline_optimizer.h"
#include "bspline_opt/gradient_descent_optimizer.h"
#include <algorithm>
#include <chrono>
#include <cmath>
// using namespace std;

namespace scan_planner
{

// 读取所有优化参数（从 common.yaml 的 optimization.* 段）。
  void BsplineOptimizer::setParam(rclcpp::Node *node)
  {
    // 小工具：读取一个 double 参数（没声明过就先声明）
    const auto get_double = [node](const std::string &name, double default_value) {
      if (!node->has_parameter(name)) node->declare_parameter<double>(name, default_value);
      return node->get_parameter(name).as_double();
    };
    // 四个代价权重：平滑 / 避障 / 可行性 / 贴合
    lambda1_ = get_double("optimization.lambda_smooth", -1.0);
    lambda2_ = get_double("optimization.lambda_collision", -1.0);
    lambda3_ = get_double("optimization.lambda_feasibility", -1.0);
    lambda4_ = get_double("optimization.lambda_fitness", -1.0);
    // 期望安全距离、速度上限、加速度上限
    dist0_ = get_double("optimization.dist0", -1.0);
    max_vel_ = get_double("optimization.max_vel", -1.0);
    max_acc_ = get_double("optimization.max_acc", -1.0);
    // 记录基准值：地形速度调节器只允许在它之下做运行时调整。
    base_max_vel_ = max_vel_;
    base_max_acc_ = max_acc_;
    // B 样条阶数（默认 3）
    if (!node->has_parameter("optimization.order")) node->declare_parameter<int>("optimization.order", 3);
    order_ = static_cast<int>(node->get_parameter("optimization.order").as_int());
    // 【P15】A* 失败时是否用障碍法线兜底
    if (!node->has_parameter("optimization.rebound_fallback_enable"))
      node->declare_parameter<bool>("optimization.rebound_fallback_enable", true);
    rebound_fallback_enable_ = node->get_parameter("optimization.rebound_fallback_enable").as_bool();
  }

// 运行时速度/加速度限制：由地形速度调节器通过 SCANPlannerManager 注入。
//   只允许在启动基准值之下调整；优化器的可行性代价会立刻使用新值。
  void BsplineOptimizer::setRuntimeLimits(double max_vel, double max_acc)
  {
    if (!std::isfinite(max_vel) || !std::isfinite(max_acc) ||
        base_max_vel_ <= 0.0 || base_max_acc_ <= 0.0)
      return;
    constexpr double kMinLimit = 0.05;
    max_vel_ = std::clamp(max_vel, kMinLimit, base_max_vel_);
    max_acc_ = std::clamp(max_acc, kMinLimit, base_max_acc_);
  }

// 注入地图，供避障查询使用。
  void BsplineOptimizer::setEnvironment(const GridMap::Ptr &env)
  {
    // 保存地图指针，避障查询要用
    this->grid_map_ = env;
  }

// 用一段线段的方向估计机器人朝向 yaw（避障查询需要朝向）。
  double BsplineOptimizer::estimateSegmentYaw(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    // 用两点连线的水平方向估计朝向（碰撞检测需要朝向）
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    // 两点几乎重合 → 无法判断，返回 0
    if (diff.squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(diff(1), diff(0));
  }

  double BsplineOptimizer::estimateControlPointYaw(const Eigen::MatrixXd &q, int id) const
  {
    // 控制点太少 → 返回 0
    if (q.cols() <= 1)
      return 0.0;

    // 用“前一个点 → 后一个点”的方向，估计该控制点处的朝向
    int prev_id = std::max(0, id - 1);
    int next_id = std::min(static_cast<int>(q.cols()) - 1, id + 1);
    return estimateSegmentYaw(q.col(prev_id), q.col(next_id));
  }

  void BsplineOptimizer::setControlPoints(const Eigen::MatrixXd &points)
  {
    // 直接设置控制点（Refine 流程用）
    cps_.points = points;
  }

  void BsplineOptimizer::setBsplineInterval(const double &ts) { bspline_interval_ = ts; }

  /* This function is very similar to check_collision_and_rebound(). 
   * It was written separately, just because I did it once and it has been running stably since March 2020.
   * But I will merge then someday.*/
  // 【P15】A* 拿不到绕行路径时的兜底：直接用“最近的障碍面 + 外法线”给出推出方向。
  //   对段内每个真的撞着的控制点：沿 8 个水平方向逐步外探（每步 = 地图分辨率），
  //   取“最先脱离障碍”的方向；障碍面点记进 base_point、外法线记进 direction。
  //   语义与 A* 版本一致：cost 仍按 (point - base)·direction >= clearance 往外推。
  void BsplineOptimizer::synthesizeReboundFromObstacle(const std::pair<int, int> &seg)
  {
    const double step = grid_map_->getResolution();
    const int k_max = std::max(1, static_cast<int>(std::ceil(0.8 / step)));
    // 26 方向：6 轴向 + 12 棱方向 + 8 体对角线
    std::vector<Eigen::Vector3d> dirs;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz)
        {
          if (dx == 0 && dy == 0 && dz == 0) continue;
          dirs.emplace_back(Eigen::Vector3d(dx, dy, dz).normalized());
        }
    int filled = 0;
    for (int j = seg.first; j <= seg.second; ++j)
    {
      if (j <= 0 || j >= static_cast<int>(cps_.points.cols()))
        continue;
      const double yaw_j = estimateControlPointYaw(cps_.points, j);
      // 局部 z 趋势：用前后控制点判断当前是上楼、下楼还是平地。
      const double z_trend = (j + 1 < static_cast<int>(cps_.points.cols()))
                                 ? cps_.points(2, j + 1) - cps_.points(2, j - 1)
                                 : 0.0;
      const bool want_up = z_trend > 0.02;
      const bool want_down = z_trend < -0.02;
      // 已有 A* 方向的点：如果缺少与趋势一致的 z 方向，补一个。
      if (!cps_.direction[j].empty())
      {
        bool has_up = false, has_down = false;
        for (const auto &d : cps_.direction[j])
        {
          if (d.z() > 0.5) has_up = true;
          if (d.z() < -0.5) has_down = true;
        }
        const double vz = want_up ? 1.0 : (want_down ? -1.0 : 0.0);
        if (std::abs(vz) < 1e-6 || (vz > 0 && has_up) || (vz < 0 && has_down))
          continue;
        int first_free_k = -1;
        for (int k = 1; k <= k_max; ++k)
        {
          const Eigen::Vector3d cand = cps_.points.col(j) + Eigen::Vector3d(0, 0, vz * step * k);
          if (grid_map_->getInflateOccupancy(cand, yaw_j) == 0)
          {
            if (first_free_k < 0) first_free_k = k;
            if (step * (k - (first_free_k - 1)) + 1e-9 < cps_.clearance + 0.10)
              continue;
            cps_.base_point[j].push_back(cps_.points.col(j) + Eigen::Vector3d(0, 0, vz * step * (first_free_k - 1)));
            cps_.direction[j].push_back(Eigen::Vector3d(0, 0, vz));
            cps_.flag_temp[j] = true;
            ++filled;
            RCLCPP_WARN(logger_,
                        "[opt] event=rebound_fallback_vert rid=%llu cp=%d dir=%s free_dist=%.2fm trend=%.2f",
                        static_cast<unsigned long long>(diag_rid_), j, vz > 0 ? "up" : "down", step * k, z_trend);
            break;
          }
        }
        continue;
      }
      if (grid_map_->getInflateOccupancy(cps_.points.col(j), yaw_j) == 0)
        continue;
      Eigen::Vector3d best_dir = Eigen::Vector3d::Zero(), best_base = cps_.points.col(j);
      Eigen::Vector3d best_vert_dir = Eigen::Vector3d::Zero(), best_vert_base = cps_.points.col(j);
      int best_k = k_max + 1;
      double best_score = std::numeric_limits<double>::infinity();
      double best_vert_dist = std::numeric_limits<double>::infinity();
      for (const auto &d : dirs)
      {
        const double h = d.head<2>().norm();
        const double yaw = h > 1e-6 ? std::atan2(d.y(), d.x()) : yaw_j;
        int first_free_k = -1;
        for (int k = 1; k <= k_max; ++k)
        {
          if (grid_map_->getInflateOccupancy(cps_.points.col(j) + d * (step * k), yaw) == 0)
          {
            if (first_free_k < 0) first_free_k = k;
            // 不能只找第一个自由点：要留出 cps_.clearance 的净空，
            //   否则优化器推出一格后又立刻碰撞，形成死循环。
            const int base_k = first_free_k - 1;
            const double out_dist = step * (k - base_k);
            if (out_dist + 1e-9 < cps_.clearance + 0.10)
              continue;
            const double dz = std::abs(d.z()) * out_dist;
            const double score = out_dist + 0.30 * dz + (std::abs(d.z()) > 0.9 ? 0.05 : 0.0);
            if (score < best_score)
            {
              best_score = score;
              best_k = k;
              best_dir = d;
              best_base = cps_.points.col(j) + d * (step * base_k);
            }
            // 只记录与局部 z 趋势一致的垂直候选。
            const bool vert_ok = (want_up && d.z() > 0.3) || (want_down && d.z() < -0.3);
            if (vert_ok && out_dist < best_vert_dist)
            {
              best_vert_dist = out_dist;
              best_vert_dir = d;
              best_vert_base = cps_.points.col(j) + d * (step * base_k);
            }
            break;
          }
        }
      }
      // 水平推出会把控制点留在台阶侧面；与趋势一致的垂直候选
      // 如果距离不差太多，优先用它。
      if (best_vert_dir.squaredNorm() > 1e-12 &&
          best_vert_dist <= step * best_k + 0.50 &&
          std::abs(best_dir.z()) < 0.3)
      {
        best_dir = best_vert_dir;
        best_base = best_vert_base;
      }
      if (best_dir.squaredNorm() < 1e-12)
      {
        RCLCPP_WARN(logger_,
                    "[opt] event=rebound_fallback_failed rid=%llu seg=(%d,%d) cp=%d radius=%.2fm pos=(%.2f,%.2f,%.2f)",
                    static_cast<unsigned long long>(diag_rid_), seg.first, seg.second, j, 0.8,
                    cps_.points(0, j), cps_.points(1, j), cps_.points(2, j));
        continue;
      }
      cps_.flag_temp[j] = true;
      cps_.base_point[j].push_back(best_base);
      cps_.direction[j].push_back(best_dir);
      RCLCPP_WARN(logger_,
                  "[opt] event=rebound_fallback_direction rid=%llu seg=(%d,%d) cp=%d "
                  "base=(%.2f,%.2f,%.2f) dir=(%.2f,%.2f,%.2f) free_dist=%.2fm",
                  static_cast<unsigned long long>(diag_rid_), seg.first, seg.second, j,
                  best_base(0), best_base(1), best_base(2),
                  best_dir(0), best_dir(1), best_dir(2), step * best_k);
      ++filled;
    }
    if (filled > 0)
      RCLCPP_WARN(logger_,
                  "[opt] event=rebound_fallback rid=%llu seg=(%d,%d) directions=%d",
                  static_cast<unsigned long long>(diag_rid_), seg.first, seg.second, filled);
  }

  // 【P20】前几个控制点由 B 样条边界固定，普通 L-BFGS 不会改动它们。
  // 若它们本身落在膨胀层里，这里先在 3D 方向找最近自由点直接拉出，再重跑优化。
  bool BsplineOptimizer::pullFirstControlPointsOut(int max_id)
  {
    if (!grid_map_ || cps_.points.cols() < 2)
      return false;

    const int limit = std::min(max_id, static_cast<int>(cps_.points.cols()) - 1);
    const double step = grid_map_->getResolution();
    const int k_max = std::max(1, static_cast<int>(std::ceil(0.8 / step)));
    bool moved = false;

    for (int j = 1; j <= limit; ++j)
    {
      const double yaw = estimateControlPointYaw(cps_.points, j);
      const Eigen::Vector3d old_pt = cps_.points.col(j);
      if (grid_map_->getInflateOccupancy(old_pt, yaw) == 0)
        continue;

      Eigen::Vector3d best_pt = old_pt;
      bool found = false;
      for (int k = 1; k <= k_max && !found; ++k)
      {
        for (int dx = -1; dx <= 1 && !found; ++dx)
          for (int dy = -1; dy <= 1 && !found; ++dy)
            for (int dz = -1; dz <= 1 && !found; ++dz)
            {
              if (dx == 0 && dy == 0 && dz == 0)
                continue;
              Eigen::Vector3d dir(dx, dy, dz);
              dir.normalize();
              const Eigen::Vector3d cand = old_pt + dir * (step * k);
              if (grid_map_->getInflateOccupancy(cand, yaw) == 0)
              {
                best_pt = cand;
                found = true;
              }
            }
      }

      if (!found)
      {
        RCLCPP_WARN(logger_,
                    "[opt] event=first_cp_escape_failed rid=%llu cp=%d radius=%.2fm pos=(%.2f,%.2f,%.2f)",
                    static_cast<unsigned long long>(diag_rid_), j, 0.8, old_pt(0), old_pt(1), old_pt(2));
        continue;
      }

      cps_.points.col(j) = best_pt;
      cps_.flag_temp[j] = false;
      cps_.base_point[j].clear();
      cps_.direction[j].clear();
      moved = true;
      RCLCPP_WARN(logger_,
                  "[opt] event=first_cp_escape rid=%llu cp=%d dist=%.2fm from=(%.2f,%.2f,%.2f) to=(%.2f,%.2f,%.2f)",
                  static_cast<unsigned long long>(diag_rid_), j, (best_pt - old_pt).norm(),
                  old_pt(0), old_pt(1), old_pt(2), best_pt(0), best_pt(1), best_pt(2));
    }
    return moved;
  }


// ==========================================================================
// 【避障准备】initControlPoints：找出“哪些控制点撞了障碍”，并算出脱困方向。
//   1. 沿轨迹逐段采样，用带朝向的碰撞检测找出“碰撞段”
//   2. 对每段碰撞的起点/终点跑一次 A*，得到一条绕行路线
//   3. 对每个撞墙的控制点：找到它与 A* 路线的交点方向，记为 direction
//      （优化时就把这个控制点沿着 direction 往外推）
// ==========================================================================
  std::vector<std::vector<Eigen::Vector3d>> BsplineOptimizer::initControlPoints(Eigen::MatrixXd &init_points, bool flag_first_init /*= true*/)
  {

    // 第一次调用时：初始化 ControlPoints 结构（容量、安全距离、控制点）
    if (flag_first_init)
    {
      cps_.clearance = dist0_;
      cps_.resize(init_points.cols());
      cps_.points = init_points;
    }
    // 每次 init/重新生成碰撞段时清空旧推出方向，避免 base_point/direction
    //   跨多次 restart 无限累积，旧障碍法线持续参与 calcDistanceCost。
    for (int j = 0; j < cps_.size; ++j)
    {
      cps_.flag_temp[j] = false;
      cps_.base_point[j].clear();
      cps_.direction[j].clear();
    }

    /*** Segment the initial trajectory according to obstacles ***/
    // 判断“碰撞状态是否稳定”的连续次数阈值
    constexpr int ENOUGH_INTERVAL = 2;
    // 采样步长：按轨迹长短自适应，保证两点之间采样足够密
    double step_size = grid_map_->getResolution() / ((init_points.col(0) - init_points.rightCols(1)).norm() / (init_points.cols() - 1)) / 2;
    // in_id / out_id：当前碰撞段的起点与终点控制点下标
    int in_id = -1, out_id = -1;
    vector<std::pair<int, int>> segment_ids;
    // 连续处于同一碰撞状态的次数
    int same_occ_state_times = ENOUGH_INTERVAL + 1;
    // 当前采样点、上一次采样点是否碰撞
    bool occ, last_occ = false;
    // 三个状态标志：是否找到碰撞段起点 / 终点 / 疑似终点
    bool flag_got_start = false, flag_got_end = false, flag_got_end_maybe = false;
    // 只检查前 2/3 的控制点
    int i_end = (int)init_points.cols() - order_ - ((int)init_points.cols() - 2 * order_) / 3; // only check closed 2/3 points.
    // 逐个控制点区间扫描
    for (int i = order_; i <= i_end; ++i)
    {
      // 在相邻两个控制点之间做细密采样
      for (double a = 1.0; a >= 0.0; a -= step_size)
      {
        // 采样点位置：在相邻两个控制点之间线性插值
        Eigen::Vector3d sample_pt = a * init_points.col(i - 1) + (1 - a) * init_points.col(i);
        // 该处的机器人朝向
        double sample_yaw = estimateSegmentYaw(init_points.col(i - 1), init_points.col(i));
        // 问地图：这里撞吗
        occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw);
        // cout << setprecision(5);
        // cout << (a * init_points.col(i-1) + (1-a) * init_points.col(i)).transpose() << " occ1=" << occ << endl;

        // 从“空”变成“撞” → 出现一个新的碰撞段
        if (occ && !last_occ)
        {
          // 状态稳定之后才确认起点（避免噪声误判）
          if (same_occ_state_times > ENOUGH_INTERVAL || i == order_)
          {
            // 记录碰撞段的起点下标
            in_id = i - 1;
            flag_got_start = true;
          }
          same_occ_state_times = 0;
          flag_got_end_maybe = false; // terminate in advance
        }
        // 从“撞”变成“空” → 这一碰撞段结束
        else if (!occ && last_occ)
        {
          // 记录碰撞段的终点下标
          out_id = i;
          flag_got_end_maybe = true;
          same_occ_state_times = 0;
        }
        else
        {
          ++same_occ_state_times;
        }

        // 稳定几拍之后才确认终点
        if (flag_got_end_maybe && (same_occ_state_times > ENOUGH_INTERVAL || (i == (int)init_points.cols() - order_)))
        {
          flag_got_end_maybe = false;
          flag_got_end = true;
        }

        last_occ = occ;

        // 起点和终点都确认了 → 把这一段记录下来
        if (flag_got_start && flag_got_end)
        {
          flag_got_start = false;
          flag_got_end = false;
          // 合法性检查通过后存入碰撞段列表
          if (in_id >= 0 && out_id >= in_id && out_id < init_points.cols())
            segment_ids.push_back(std::pair<int, int>(in_id, out_id));
          else
            RCLCPP_WARN(logger_,
                        "Skip invalid collision segment: in_id=%d, out_id=%d", in_id, out_id);
        }
      }
    }

    /*** a star search ***/
    vector<vector<Eigen::Vector3d>> a_star_paths;
    // 对每一段碰撞各跑一次 A*
    for (size_t i = 0; i < segment_ids.size(); ++i)
    {
      //cout << "in=" << in.transpose() << " out=" << out.transpose() << endl;
      // 用这段的起点/终点控制点作为 A* 的起终点
      Eigen::Vector3d in(init_points.col(segment_ids[i].first)), out(init_points.col(segment_ids[i].second));
      // 开始 A* 搜索
      a_star_->setDiagContext(diag_rid_, static_cast<int>(i), diag_verbose_);
      ASTAR_RET ret = a_star_->AstarSearch(grid_map_->getResolution(), in, out);
        if (ret != ASTAR_RET::SUCCESS)
        {
          // 【诊断】A* 失败一次打全：类型 / 段号 / 段长 / 两端坐标 / 两端是否在膨胀区(1=障碍 0=空 -1=出图)
          const int id_in = segment_ids[i].first, id_out = segment_ids[i].second;
          RCLCPP_WARN(logger_,
              "[A-star FAIL] type=%s seg(in_id=%d,out_id=%d) len=%.2fm | in=(%.2f,%.2f,%.2f) occ_in=%d | "
              "out=(%.2f,%.2f,%.2f) occ_out=%d adj_s=%.2fm adj_e=%.2fm rid=%llu",
              replanFailureToString(ret == ASTAR_RET::INIT_ERR ? ReplanFailure::ASTAR_INIT_ERR
                                                               : ReplanFailure::ASTAR_NO_PATH),
              id_in, id_out, (out - in).norm(),
              in.x(), in.y(), in.z(),
              grid_map_->getInflateOccupancy(in, estimateControlPointYaw(cps_.points, id_in)),
              out.x(), out.y(), out.z(),
              grid_map_->getInflateOccupancy(out, estimateControlPointYaw(cps_.points, id_out)),
              a_star_->getLastStartAdjust(), a_star_->getLastEndAdjust(),
              static_cast<unsigned long long>(diag_rid_));
        }
      if (ret == ASTAR_RET::SUCCESS)
      {
        // 取出 A* 找到的绕行路径
        vector<Eigen::Vector3d> path = a_star_->getPath();
        if (path.size() < 2)
        {
          // A* 返回的路径太短 → 这一段拿不到推出方向，但不必放弃整条优化
          RCLCPP_WARN(logger_,
                      "A-star path has fewer than 2 points; keep optimizing without a rebound direction rid=%llu seg=%d",
                      static_cast<unsigned long long>(diag_rid_), static_cast<int>(i));
          a_star_paths.push_back(std::vector<Eigen::Vector3d>());
          continue;
        }
        // 保存这条路径（后面只用来确定“往哪边推”）
        a_star_paths.push_back(path);
      }
      else
      {
        // A* 失败：不再放弃整条优化（旧实现在这里 return，只要第一段（往往就是起点所在
        // 的那段）搜不出来，整个 replan 就直接失败，机器狗原地不动 → 死锁）。
        // 这里 push 一条空路径，保持 a_star_paths 与 segment_ids 一一对应，后面 assign
        // 阶段会自动跳过它（这一段没有推出方向）。优化器仍有机会靠平滑项/避障项绕开；
        // 真的绕不开时，会在收尾的碰撞检查里以 START_IN_OBSTACLE / OPTIMIZE_FAILED 等
        // 更准确的原因失败。
        // 注意：这里不写 last_failure_，避免"还能继续优化"的情况被上报成一次硬失败。
        RCLCPP_WARN(logger_,
                    "A-star failed on a collision segment (ret=%d): in=(%.2f,%.2f,%.2f) out=(%.2f,%.2f,%.2f) seg_len=%.2f m; "
                    "keep optimizing without a rebound direction",
                    static_cast<int>(ret), in(0), in(1), in(2), out(0), out(1), out(2), (out - in).norm());
        a_star_paths.push_back(std::vector<Eigen::Vector3d>());
      }
    }

    /*** calculate bounds ***/
    int id_low_bound, id_up_bound;
    vector<std::pair<int, int>> bounds(segment_ids.size());
    // 给每段计算一个“允许影响的控制点范围”，避免相邻段互相干扰
    for (size_t i = 0; i < segment_ids.size(); i++)
    {

      // 第一段：下界从第 order_ 个控制点开始
      if (i == 0) // first segment
      {
        id_low_bound = order_;
        if (segment_ids.size() > 1)
        {
          id_up_bound = (int)(((segment_ids[0].second + segment_ids[1].first) - 1.0f) / 2); // id_up_bound : -1.0f fix()
        }
        else
        {
          id_up_bound = init_points.cols() - order_ - 1;
        }
      }
      // 最后一段：上界到倒数第 order_ 个控制点
      else if (i == segment_ids.size() - 1) // last segment, i != 0 here
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = init_points.cols() - order_ - 1;
      }
      // 中间段：上下界取相邻两段的中点
      else
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = (int)(((segment_ids[i].second + segment_ids[i + 1].first) - 1.0f) / 2);  // id_up_bound : -1.0f fix()
      }

      // 记录这一段的可用范围
      bounds[i] = std::pair<int, int>(id_low_bound, id_up_bound);
    }

    // cout << "+++++++++" << endl;
    // for ( int j=0; j<bounds.size(); ++j )
    // {
    //   cout << bounds[j].first << "  " << bounds[j].second << endl;
    // }

    /*** Adjust segment length ***/
    vector<std::pair<int, int>> final_segment_ids(segment_ids.size());
    // 每段至少要有的点数比例（0 表示不做扩段）
    constexpr double MINIMUM_PERCENT = 0.0; // Each segment is guaranteed to have sufficient points to generate sufficient thrust
    int minimum_points = round(init_points.cols() * MINIMUM_PERCENT), num_points;
    for (size_t i = 0; i < segment_ids.size(); i++)
    {
      /*** Adjust segment length ***/
      // 这一段现在有多少个控制点
      num_points = segment_ids[i].second - segment_ids[i].first + 1;
      //cout << "i = " << i << " first = " << segment_ids[i].first << " second = " << segment_ids[i].second << endl;
      // 太短就向两侧扩展一点（保证有足够点数产生推力）
      if (num_points < minimum_points)
      {
        double add_points_each_side = (int)(((minimum_points - num_points) + 1.0f) / 2);

        // 扩展后不能超出 bounds 允许的范围
        final_segment_ids[i].first = segment_ids[i].first - add_points_each_side >= bounds[i].first ? segment_ids[i].first - add_points_each_side : bounds[i].first;

        final_segment_ids[i].second = segment_ids[i].second + add_points_each_side <= bounds[i].second ? segment_ids[i].second + add_points_each_side : bounds[i].second;
      }
      // 长度够，就用原来的范围
      else
      {
        final_segment_ids[i].first = segment_ids[i].first;
        final_segment_ids[i].second = segment_ids[i].second;
      }

      //cout << "final:" << "i = " << i << " first = " << final_segment_ids[i].first << " second = " << final_segment_ids[i].second << endl;
    }

    /*** Assign data to each segment ***/
    for (size_t i = 0; i < segment_ids.size(); i++)
    {
      // A* 路径缺失 → 跳过这一段
      if (i >= a_star_paths.size() || a_star_paths[i].size() < 2)
      {
        // 【P15】没有 A* 路径 → 用“障碍面 + 外法线”兜底给出推出方向（同一套语义）
        if (rebound_fallback_enable_)
          synthesizeReboundFromObstacle(segment_ids[i]);
        RCLCPP_WARN(logger_,
                    "Skip invalid A-star path while assigning control point directions");
        continue;
      }

      // step 1
      // step1：先清空这一段的“已处理”标记
      for (int j = final_segment_ids[i].first; j <= final_segment_ids[i].second; ++j)
        cps_.flag_temp[j] = false;

      // step 2
      int got_intersection_id = -1;
      int got_this = -1;
      // step2：逐个控制点求它与 A* 路径的交点
      for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j)
      {
        got_this = -1;
        // 控制点处的切线方向（用来判断交点在哪一侧）
        Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)),
            intersection_point = Eigen::Vector3d::Zero();
        // 从 A* 路径的中点开始，向两侧搜索
        int Astar_id = a_star_paths[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
        // 用“投影值”的符号变化来判断是否跨过交点
        double val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law), last_val = val;
        // 沿 A* 路径逐点步进
        while (Astar_id >= 0 && Astar_id < (int)a_star_paths[i].size())
        {
          last_Astar_id = Astar_id;

          // 投影为正往一侧走、为负往另一侧走
          if (val >= 0)
            --Astar_id;
          else
            ++Astar_id;

          if (Astar_id < 0 || Astar_id >= (int)a_star_paths[i].size())
            break;

          val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);

          // 符号翻转 → 说明找到了交点
          if (val * last_val <= 0 && (abs(val) > 0 || abs(last_val) > 0)) // val = last_val = 0.0 is not allowed
          {
            // 求交点的分母（接近 0 说明平行，放弃）
            const double denom = ctrl_pts_law.dot(a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]);
            if (std::abs(denom) < 1e-8)
              break;

            // 用线性插值算出精确的交点
            intersection_point =
                a_star_paths[i][Astar_id] +
                ((a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]) *
                 (ctrl_pts_law.dot(cps_.points.col(j) - a_star_paths[i][Astar_id]) / denom) // = t
                );

            //cout << "i=" << i << " j=" << j << " Astar_id=" << Astar_id << " last_Astar_id=" << last_Astar_id << " intersection_point = " << intersection_point.transpose() << endl;

            got_this = j;
            break;
          }
        }

        // 找到交点后：从控制点朝交点方向走，一直找到障碍表面
        if (got_this >= 0)
        {
          cps_.flag_temp[j] = true;
          // 控制点到交点的距离
          double length = (intersection_point - cps_.points.col(j)).norm();
          if (length > 1e-5)
          {
            // 从交点往回逐格采样
            for (double a = length; a >= 0.0; a -= grid_map_->getResolution())
            {
              // 采样点位置（在控制点与交点之间按比例插值）
              Eigen::Vector3d sample_pt = (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j);
              double sample_yaw = estimateControlPointYaw(cps_.points, j);
              // 该采样点是否被障碍占据
              occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw);

              // 撞到了、或已经退回到控制点附近 → 在此记录推出方向和障碍面点
              if (occ || a < grid_map_->getResolution())
              {
                if (occ)
                  a += grid_map_->getResolution();
                // 障碍表面上的点（作为推出方向的起点）
                cps_.base_point[j].push_back((a / length) * intersection_point + (1 - a / length) * cps_.points.col(j));
                // 推出方向（单位向量），优化时沿它把控制点往外推
                cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
                break;
              }
            }
          }
        }
      }

        if (got_this >= 0)
          got_intersection_id = got_this;

      /* Corner case: the segment length is too short. Here the control points may outside the A* path, leading to opposite gradient direction. So I have to take special care of it */
      // 特例：碰撞段只跨 1 个控制点（此时交点可能算错，方向会反，需要特殊处理）
      if (segment_ids[i].second - segment_ids[i].first == 1)
      {
        // 用这一小段的方向和两端点的中点来找交点
        Eigen::Vector3d ctrl_pts_law(cps_.points.col(segment_ids[i].second) - cps_.points.col(segment_ids[i].first)), intersection_point;
        Eigen::Vector3d middle_point = (cps_.points.col(segment_ids[i].second) + cps_.points.col(segment_ids[i].first)) / 2;
        int Astar_id = a_star_paths[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
        double val = (a_star_paths[i][Astar_id] - middle_point).dot(ctrl_pts_law), last_val = val;
        while (Astar_id >= 0 && Astar_id < (int)a_star_paths[i].size())
        {
          last_Astar_id = Astar_id;

          if (val >= 0)
            --Astar_id;
          else
            ++Astar_id;

          if (Astar_id < 0 || Astar_id >= (int)a_star_paths[i].size())
            break;

          val = (a_star_paths[i][Astar_id] - middle_point).dot(ctrl_pts_law);

          if (val * last_val <= 0 && (abs(val) > 0 || abs(last_val) > 0)) // val = last_val = 0.0 is not allowed
          {
            const double denom = ctrl_pts_law.dot(a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]);
            if (std::abs(denom) < 1e-8)
              break;

            intersection_point =
                a_star_paths[i][Astar_id] +
                ((a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]) *
                 (ctrl_pts_law.dot(middle_point - a_star_paths[i][Astar_id]) / denom) // = t
                );

            // 交点必须离中点足够远（超过 1cm）才算有效
            if ((intersection_point - middle_point).norm() > 0.01) // 1cm.
            {
              // 记录方向和障碍面点
              cps_.flag_temp[segment_ids[i].first] = true;
              cps_.base_point[segment_ids[i].first].push_back(cps_.points.col(segment_ids[i].first));
              cps_.direction[segment_ids[i].first].push_back((intersection_point - middle_point).normalized());

              got_intersection_id = segment_ids[i].first;
            }
            break;
          }
        }
      }

      //step 3
      // step3：把求出的方向向两侧“传播”给还没处理的控制点
      if (got_intersection_id >= 0)
      {
        // 向后传播
        for (int j = got_intersection_id + 1; j <= final_segment_ids[i].second; ++j)
          if (!cps_.flag_temp[j] &&
              !cps_.base_point[j - 1].empty() && !cps_.direction[j - 1].empty())
          {
            cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
            cps_.direction[j].push_back(cps_.direction[j - 1].back());
          }

        // 向前传播
        for (int j = got_intersection_id - 1; j >= final_segment_ids[i].first; --j)
          if (!cps_.flag_temp[j] &&
              !cps_.base_point[j + 1].empty() && !cps_.direction[j + 1].empty())
          {
            cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
            cps_.direction[j].push_back(cps_.direction[j + 1].back());
          }
      }
      else
      {
        // Just ignore, it does not matter ^_^.
        // ROS_ERROR("Failed to generate direction! segment_id=%d", i);
      }
      // A* 路径存在但部分控制点仍没有方向时，用三维障碍面外法线兜底。
      if (rebound_fallback_enable_)
        synthesizeReboundFromObstacle(segment_ids[i]);
    }

    return a_star_paths;
  }

  int BsplineOptimizer::earlyExit(void *func_data, const double * /*x*/, const double * /*g*/,
                                  const double /*fx*/, const double /*xnorm*/, const double /*gnorm*/,
                                  const double /*step*/, int /*n*/, int /*k*/, int /*ls*/)
  {
    // earlyExit 回调：把 user data 转回优化器对象
    BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);
    // cout << "k=" << k << endl;
    // cout << "opt->flag_continue_to_optimize_=" << opt->flag_continue_to_optimize_ << endl;
    // 返回 true 就是告诉 L-BFGS：“请提前停止优化”
    return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
  }

// L-BFGS 回调（Rebound）：把一维数组 x 还原成控制点，算出总代价和梯度。
  double BsplineOptimizer::costFunctionRebound(void *func_data, const double *x, double *grad, const int n)
  {
    // L-BFGS 回调：把 user data 转回优化器对象
    BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

    double cost;
    // 交给 combineCostRebound 计算总代价与梯度
    opt->combineCostRebound(x, grad, cost, n);

    // 迭代次数 +1（避障项靠它判断“轨迹是否已经足够平滑”）
    opt->iter_num_ += 1;
    return cost;
  }

  double BsplineOptimizer::costFunctionRefine(void *func_data, const double *x, double *grad, const int n)
  {
    BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

    double cost;
    // Refine 版：换成含“贴合项”的代价函数
    opt->combineCostRefine(x, grad, cost, n);

    opt->iter_num_ += 1;
    return cost;
  }

// 【代价项 2：避障】对每个撞墙的控制点，算它离障碍多远、够不够安全距离，
// 不够就产生一个“沿 direction 往外推”的梯度。
// 注意：只有等轨迹已经比较平滑时（iter_num 较大）才开始考虑避障，避免一开始乱推。
  void BsplineOptimizer::calcDistanceCostRebound(const Eigen::MatrixXd &q, double &cost,
                                                 Eigen::MatrixXd &gradient, int iter_num, double smoothness_cost)
  {
    // 代价清零
    cost = 0.0;
    // 只处理中间的控制点
    int end_idx = q.cols() - order_;
    // demarcation：安全距离的分界点，用来切换两段不同的惩罚曲线
    double demarcation = cps_.clearance;
    // 二次曲线系数（让两段惩罚在分界点处能平滑衔接）
    double a = 3 * demarcation, b = -3 * pow(demarcation, 2), c = pow(demarcation, 3);

    // 默认不打断优化
    force_stop_type_ = DONT_STOP;
    // 只有当“已经迭代几次、轨迹比较平滑”时，才真正开始避障
    if (iter_num > 3 && smoothness_cost / (cps_.size - 2 * order_) < 0.1) // 0.1 is an experimental value that indicates the trajectory is smooth enough.
    {
      // 检查是否出现新碰撞，并更新推出方向
      check_collision_and_rebound();
    }

    /*** calculate distance cost and gradient ***/
    // 遍历每个需要避障的控制点
    for (auto i = order_; i < end_idx; ++i)
    {
      // 一个控制点可能对应多个推出方向
      for (size_t j = 0; j < cps_.direction[i].size(); ++j)
      {
        // 控制点沿推出方向“已经脱离障碍”的距离
        double dist = (cps_.points.col(i) - cps_.base_point[i][j]).dot(cps_.direction[i][j]);
        // 距离安全值还差多少
        double dist_err = cps_.clearance - dist;
        Eigen::Vector3d dist_grad = cps_.direction[i][j];

        // 已经足够安全 → 不惩罚
        if (dist_err < 0)
        {
          /* do nothing */
        }
        // 轻微不足 → 用三次曲线惩罚（靠近分界点时增长柔和）
        else if (dist_err < demarcation)
        {
          // 代价增加
          cost += pow(dist_err, 3);
          // 梯度：沿推出方向往回推（负号 = 远离障碍的方向）
          gradient.col(i) += -3.0 * dist_err * dist_err * dist_grad;
        }
        // 严重不足 → 用二次曲线惩罚（增长更快）
        else
        {
          // 代价增加
          cost += a * dist_err * dist_err + b * dist_err + c;
          // 梯度
          gradient.col(i) += -(2.0 * a * dist_err + b) * dist_grad;
        }
      }
    }
  }

// 【代价项 3：贴合】让轨迹别离参考点 ref_pts_ 太远。
// 而且是“各向异性”的：纵向允许偏 25 倍，横向只允许偏 1 倍（横向更严格）。
  void BsplineOptimizer::calcFitnessCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient)
  {

    // 贴合项：让优化后的轨迹不要离参考点太远
    cost = 0.0;

    int end_idx = q.cols() - order_;

    // def: f = |x*v|^2/a^2 + |x×v|^2/b^2
    // 各向异性权重：纵向（沿轨迹方向）允许偏 25 倍，横向只允许 1 倍
    double a2 = 25, b2 = 1;
    // 遍历控制点
    for (auto i = order_ - 1; i < end_idx + 1; ++i)
    {
      // 偏差 x = 曲线上的点 与 参考点 之差
      Eigen::Vector3d x = (q.col(i - 1) + 4 * q.col(i) + q.col(i + 1)) / 6.0 - ref_pts_[i - 1];
      // 参考点处的切线方向 v（用来区分纵向与横向）
      Eigen::Vector3d v = (ref_pts_[i] - ref_pts_[i - 2]).normalized();

      // 把偏差拆成“纵向分量”和“横向分量”
      double xdotv = x.dot(v);
      Eigen::Vector3d xcrossv = x.cross(v);

      // 代价 = 纵向偏差²/25 + 横向偏差²/1
      double f = pow((xdotv), 2) / a2 + pow(xcrossv.norm(), 2) / b2;
      cost += f;

      Eigen::Matrix3d m;
      // 叉乘的反对称矩阵形式，方便求导
      m << 0, -v(2), v(1), v(2), 0, -v(0), -v(1), v(0), 0;
      // 代价对偏差 x 的导数
      Eigen::Vector3d df_dx = 2 * xdotv / a2 * v + 2 / b2 * m * xcrossv;

      // 用 (1,4,1)/6 的权重把导数分摊回三个控制点
      gradient.col(i - 1) += df_dx / 6;
      gradient.col(i) += 4 * df_dx / 6;
      gradient.col(i + 1) += df_dx / 6;
    }
  }

// 【代价项 1：平滑】用相邻控制点的四阶差分（近似加加速度 jerk）衡量抖动，
// 越抖代价越大；梯度就是把 jerk 按 [-1,+3,-3,+1] 的权重分摊回四个控制点。
  void BsplineOptimizer::calcSmoothnessCost(const Eigen::MatrixXd &q, double &cost,
                                            Eigen::MatrixXd &gradient, bool falg_use_jerk /* = true*/)
  {

    // 平滑项：用四阶差分近似“加加速度 jerk”衡量抖动
    cost = 0.0;

    // 默认用 jerk（比用加速度更严格、更平滑）
    if (falg_use_jerk)
    {
      Eigen::Vector3d jerk, temp_j;

      // 遍历每四个相邻控制点
      for (int i = 0; i < q.cols() - 3; i++)
      {
        /* evaluate jerk */
        // 四阶差分 = 近似的 jerk
        jerk = q.col(i + 3) - 3 * q.col(i + 2) + 3 * q.col(i + 1) - q.col(i);
        // 代价 = jerk 的平方（越抖代价越大）
        cost += jerk.squaredNorm();
        temp_j = 2.0 * jerk;
        /* jerk gradient */
        // 梯度：把 jerk 按 (-1, +3, -3, +1) 的权重分摊回四个控制点
        gradient.col(i + 0) += -temp_j;
        gradient.col(i + 1) += 3.0 * temp_j;
        gradient.col(i + 2) += -3.0 * temp_j;
        gradient.col(i + 3) += temp_j;
      }
    }
    // 备用方案：用加速度（二阶差分）代替 jerk
    else
    {
      Eigen::Vector3d acc, temp_acc;

      for (int i = 0; i < q.cols() - 2; i++)
      {
        /* evaluate acc */
        // 二阶差分 = 近似的加速度
        acc = q.col(i + 2) - 2 * q.col(i + 1) + q.col(i);
        cost += acc.squaredNorm();
        temp_acc = 2.0 * acc;
        /* acc gradient */
        // 梯度按 (1, -2, 1) 分摊到三个控制点
        gradient.col(i + 0) += temp_acc;
        gradient.col(i + 1) += -2.0 * temp_acc;
        gradient.col(i + 2) += temp_acc;
      }
    }
  }

// 【代价项 4：可行性】速度/加速度超过上限就按超出的平方惩罚，
// 梯度把控制点往“减速”的方向推。
  void BsplineOptimizer::calcFeasibilityCost(const Eigen::MatrixXd &q, double &cost,
                                             Eigen::MatrixXd &gradient)
  {

    // 下面这一大段被 #ifdef 关掉了（是另一种更平滑的可行性实现），实际编译不到
    //#define SECOND_DERIVATIVE_CONTINOUS

#ifdef SECOND_DERIVATIVE_CONTINOUS

    cost = 0.0;
    double demarcation = 1.0; // 1m/s, 1m/s/s
    double ar = 3 * demarcation, br = -3 * pow(demarcation, 2), cr = pow(demarcation, 3);
    double al = ar, bl = -br, cl = cr;

    /* abbreviation */
    double ts, ts_inv2, ts_inv3;
    ts = bspline_interval_;
    ts_inv2 = 1 / ts / ts;
    ts_inv3 = 1 / ts / ts / ts;

    /* velocity feasibility */
    for (int i = 0; i < q.cols() - 1; i++)
    {
      Eigen::Vector3d vi = (q.col(i + 1) - q.col(i)) / ts;

      for (int j = 0; j < 3; j++)
      {
        if (vi(j) > max_vel_ + demarcation)
        {
          double diff = vi(j) - max_vel_;
          cost += (ar * diff * diff + br * diff + cr) * ts_inv3; // multiply ts_inv3 to make vel and acc has similar magnitude

          double grad = (2.0 * ar * diff + br) / ts * ts_inv3;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else if (vi(j) > max_vel_)
        {
          double diff = vi(j) - max_vel_;
          cost += pow(diff, 3) * ts_inv3;
          ;

          double grad = 3 * diff * diff / ts * ts_inv3;
          ;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else if (vi(j) < -(max_vel_ + demarcation))
        {
          double diff = vi(j) + max_vel_;
          cost += (al * diff * diff + bl * diff + cl) * ts_inv3;

          double grad = (2.0 * al * diff + bl) / ts * ts_inv3;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else if (vi(j) < -max_vel_)
        {
          double diff = vi(j) + max_vel_;
          cost += -pow(diff, 3) * ts_inv3;

          double grad = -3 * diff * diff / ts * ts_inv3;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else
        {
          /* nothing happened */
        }
      }
    }

    /* acceleration feasibility */
    for (int i = 0; i < q.cols() - 2; i++)
    {
      Eigen::Vector3d ai = (q.col(i + 2) - 2 * q.col(i + 1) + q.col(i)) * ts_inv2;

      for (int j = 0; j < 3; j++)
      {
        if (ai(j) > max_acc_ + demarcation)
        {
          double diff = ai(j) - max_acc_;
          cost += ar * diff * diff + br * diff + cr;

          double grad = (2.0 * ar * diff + br) * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else if (ai(j) > max_acc_)
        {
          double diff = ai(j) - max_acc_;
          cost += pow(diff, 3);

          double grad = 3 * diff * diff * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else if (ai(j) < -(max_acc_ + demarcation))
        {
          double diff = ai(j) + max_acc_;
          cost += al * diff * diff + bl * diff + cl;

          double grad = (2.0 * al * diff + bl) * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else if (ai(j) < -max_acc_)
        {
          double diff = ai(j) + max_acc_;
          cost += -pow(diff, 3);

          double grad = -3 * diff * diff * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else
        {
          /* nothing happened */
        }
      }
    }

#else

    // 注意：上面那一段（#ifdef 内的）是另一种实现，本编译配置下不生效；实际走下面这段
    cost = 0.0;
    /* abbreviation */
    double ts, /*vm2, am2, */ ts_inv2;
    // vm2 = max_vel_ * max_vel_;
    // am2 = max_acc_ * max_acc_;

    // 时间间隔，以及它的平方的倒数（算法里反复用到）
    ts = bspline_interval_;
    ts_inv2 = 1 / ts / ts;

    /* velocity feasibility */
    // 逐段检查速度是否超限
    for (int i = 0; i < q.cols() - 1; i++)
    {
      // 该段速度 = 相邻控制点之差 ÷ 时间间隔
      Eigen::Vector3d vi = (q.col(i + 1) - q.col(i)) / ts;

      //cout << "temp_v * vi=" ;
      // 三个坐标轴分别判断
      for (int j = 0; j < 3; j++)
      {
        // 正向超速 → 按“超出量的平方”惩罚
        if (vi(j) > max_vel_)
        {
          // cout << "fuck VEL" << endl;
          // cout << vi(j) << endl;
          // 代价增加
          cost += pow(vi(j) - max_vel_, 2) * ts_inv2; // multiply ts_inv3 to make vel and acc has similar magnitude

          // 梯度：把相邻两个控制点往“彼此靠近（减速）”的方向推
          gradient(j, i + 0) += -2 * (vi(j) - max_vel_) / ts * ts_inv2;
          gradient(j, i + 1) += 2 * (vi(j) - max_vel_) / ts * ts_inv2;
        }
        // 反向超速同理
        else if (vi(j) < -max_vel_)
        {
          cost += pow(vi(j) + max_vel_, 2) * ts_inv2;

          gradient(j, i + 0) += -2 * (vi(j) + max_vel_) / ts * ts_inv2;
          gradient(j, i + 1) += 2 * (vi(j) + max_vel_) / ts * ts_inv2;
        }
        else
        {
          /* code */
        }
      }
    }

    /* acceleration feasibility */
    // 逐段检查加速度是否超限（用二阶差分）
    for (int i = 0; i < q.cols() - 2; i++)
    {
      // 加速度 = 二阶差分 ÷ 时间间隔的平方
      Eigen::Vector3d ai = (q.col(i + 2) - 2 * q.col(i + 1) + q.col(i)) * ts_inv2;

      //cout << "temp_a * ai=" ;
      for (int j = 0; j < 3; j++)
      {
        // 正向超加速度 → 惩罚
        if (ai(j) > max_acc_)
        {
          // cout << "fuck ACC" << endl;
          // cout << ai(j) << endl;
          // 代价增加
          cost += pow(ai(j) - max_acc_, 2);

          // 梯度按 (1, -2, 1) 的权重分摊到三个控制点
          gradient(j, i + 0) += 2 * (ai(j) - max_acc_) * ts_inv2;
          gradient(j, i + 1) += -4 * (ai(j) - max_acc_) * ts_inv2;
          gradient(j, i + 2) += 2 * (ai(j) - max_acc_) * ts_inv2;
        }
        // 反向超加速度同理
        else if (ai(j) < -max_acc_)
        {
          cost += pow(ai(j) + max_acc_, 2);

          gradient(j, i + 0) += 2 * (ai(j) + max_acc_) * ts_inv2;
          gradient(j, i + 1) += -4 * (ai(j) + max_acc_) * ts_inv2;
          gradient(j, i + 2) += 2 * (ai(j) + max_acc_) * ts_inv2;
        }
        else
        {
          /* code */
        }
      }
      //cout << endl;
    }

#endif
  }

  // A3：按给定 A* 路径，为段 [first, second] 内的控制点写入 base_point / direction。
  //
  // 语义契约（这段几何逻辑只保留这一份实现，调用点不要再复制）：
  //   · 只有“本控制点自己找到了交点”才允许使用该交点；交点变量必须初始化；
  //   · flag_temp[j] == true  ⇔  direction[j] 非空（单一真相，便于回归测试）；
  //   · 返回“最后一个真正写入了方向的点”作为传播种子（-1 = 本段任何点都没有方向）；
  //   · 向两侧传播前先检查邻居非空，绝不对空 vector 取 back()。
  //
  // 背景：这段逻辑原先在 check_collision_and_rebound() 与 initControlPoints() 里各有一份。
  //   本处那份曾把“段级粘滞开关”当成点级判据，导致没有交点的控制点拿未初始化内存算方向。
  int BsplineOptimizer::assignReboundDirections(int first, int second,
                                                const std::vector<Eigen::Vector3d> &astar_path)
  {
    if (!grid_map_ || astar_path.size() < 2 || first + 1 >= second)
      return -1;

    // step 1：清空本段的“已处理”标记
    for (int j = first; j <= second; ++j)
      cps_.flag_temp[j] = false;

    int seed = -1; // 最后一个真正写入了方向的点
    // step 2：逐点求“控制点切线”与 A* 路径的交点，再从交点回到障碍表面
    for (int j = first + 1; j < second; ++j)
    {
      const Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1));
      // 必须初始化：只有 got_this 为真时才会读取它
      Eigen::Vector3d intersection_point = Eigen::Vector3d::Zero();
      bool got_this = false;

      int Astar_id = static_cast<int>(astar_path.size()) / 2;
      int last_Astar_id = Astar_id;
      double val = (astar_path[Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);
      double last_val = val;
      while (Astar_id >= 0 && Astar_id < static_cast<int>(astar_path.size()))
      {
        last_Astar_id = Astar_id;
        if (val >= 0)
          --Astar_id;
        else
          ++Astar_id;
        if (Astar_id < 0 || Astar_id >= static_cast<int>(astar_path.size()))
          break;

        val = (astar_path[Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);
        if (val * last_val <= 0 && (std::abs(val) > 0 || std::abs(last_val) > 0))
        {
          const double denom = ctrl_pts_law.dot(astar_path[Astar_id] - astar_path[last_Astar_id]);
          if (std::abs(denom) < 1e-8)
            break;
          intersection_point =
              astar_path[Astar_id] +
              (astar_path[Astar_id] - astar_path[last_Astar_id]) *
                  (ctrl_pts_law.dot(cps_.points.col(j) - astar_path[Astar_id]) / denom);
          got_this = true;
          break;
        }
      }
      // 本点没有交点 → 留给传播/兜底；绝不复用上一个点的交点
      if (!got_this)
        continue;

      const double length = (intersection_point - cps_.points.col(j)).norm();
      // 交点几乎与控制点重合（或为 NaN）→ 本点没有有效方向；保留 seed 供传播
      if (!(length > 1e-5))
        continue;

      for (double a = length; a >= 0.0; a -= grid_map_->getResolution())
      {
        const Eigen::Vector3d sample_pt =
            (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j);
        const double sample_yaw = estimateControlPointYaw(cps_.points, j);
        const bool occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw) != 0;
        if (occ || a < grid_map_->getResolution())
        {
          if (occ)
            a += grid_map_->getResolution();
          cps_.base_point[j].push_back(
              (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j));
          cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
          break;
        }
      }
      // 只有真的写入了方向，才认为本点“已处理”并把它作为传播种子
      if (cps_.direction[j].empty())
        continue;
      cps_.flag_temp[j] = true;
      seed = j;
    }

    // step 3：把最后一个有效方向向两侧传播给还没有方向的点
    if (seed >= 0)
    {
      for (int j = seed + 1; j <= second; ++j)
        if (!cps_.flag_temp[j] && !cps_.base_point[j - 1].empty() &&
            !cps_.direction[j - 1].empty())
        {
          cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
          cps_.direction[j].push_back(cps_.direction[j - 1].back());
          cps_.flag_temp[j] = true;
        }
      for (int j = seed - 1; j >= first; --j)
        if (!cps_.flag_temp[j] && !cps_.base_point[j + 1].empty() &&
            !cps_.direction[j + 1].empty())
        {
          cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
          cps_.direction[j].push_back(cps_.direction[j + 1].back());
          cps_.flag_temp[j] = true;
        }
    }
    return seed;
  }

// 优化过程中“回头看”：检查是否出现新的碰撞，若发现就重新跑 A*、
// 重新算 direction，并请求 L-BFGS 中止当前这轮（STOP_FOR_REBOUND）。
  bool BsplineOptimizer::check_collision_and_rebound(void)
  {

    // 只检查到倒数第 order_ 个控制点
    int end_idx = cps_.size - order_;
    /*** Check and segment the initial trajectory according to obstacles ***/
    // in_id / out_id：本次碰撞段的起点与终点下标
    int in_id, out_id;
    vector<std::pair<int, int>> segment_ids;
    bool flag_new_obs_valid = false;
    // 只看前 2/3（后段反正会重规划）
    int i_end = end_idx - (end_idx - order_) / 3;
    for (int i = order_ - 1; i <= i_end; ++i)
    {

      // 问地图：这个控制点撞上了吗
      bool occ = grid_map_->getInflateOccupancy(cps_.points.col(i), estimateControlPointYaw(cps_.points, i));

      /*** check if the new collision will be valid ***/
      // 如果撞了，再判断这是不是“真正的新碰撞”
      if (occ)
      {
        for (size_t k = 0; k < cps_.direction[i].size(); ++k)
        {
          // 若它还没被推离上一次的障碍面 → 说明是同一个老碰撞，不算新的
          if ((cps_.points.col(i) - cps_.base_point[i][k]).dot(cps_.direction[i][k]) < 1 * grid_map_->getResolution()) // current point is outside all the collision_points.
          {
            occ = false; // Not really takes effect, just for better hunman understanding.
            break;
          }
        }
      }

      // 确认是新碰撞 → 开始记录这一段
      if (occ)
      {
        flag_new_obs_valid = true;

        // 向前找第一个“没撞”的控制点，作为这一段起点
        int j;
        for (j = i - 1; j >= 0; --j)
        {
          occ = grid_map_->getInflateOccupancy(cps_.points.col(j), estimateControlPointYaw(cps_.points, j));
          if (!occ)
          {
            in_id = j;
            break;
          }
        }
        // 一路找到头都没找到 → 说明机器人本身已经在障碍里
        if (j < 0) // fail to get the obs free point
        {
          RCLCPP_ERROR(logger_, "[opt] event=robot_in_obstacle rid=%llu",
                       static_cast<unsigned long long>(diag_rid_));
          in_id = 0;
        }

        // 向后找第一个“没撞”的控制点，作为这一段终点
        for (j = i + 1; j < cps_.size; ++j)
        {
          occ = grid_map_->getInflateOccupancy(cps_.points.col(j), estimateControlPointYaw(cps_.points, j));

          if (!occ)
          {
            out_id = j;
            break;
          }
        }
        // 连终点都在障碍里 → 这条轨迹救不回来，标记为错误并停止
        if (j >= cps_.size) // fail to get the obs free point
        {
          RCLCPP_WARN(logger_,
                      "[opt] event=terminal_in_obstacle rid=%llu",
                      static_cast<unsigned long long>(diag_rid_));

          force_stop_type_ = STOP_FOR_ERROR;
          return false;
        }

        // 跳过这一整段，继续往后检查
        i = j + 1;

        segment_ids.push_back(std::pair<int, int>(in_id, out_id));
      }
    }

    // 确实发现了新碰撞 → 对每段重新跑 A*，重新算脱困方向
    if (flag_new_obs_valid)
    {
      // 发现新碰撞后才清空旧方向；否则保留上一轮方向给优化器继续用。
      for (int j = 0; j < cps_.size; ++j)
      {
        cps_.flag_temp[j] = false;
        cps_.base_point[j].clear();
        cps_.direction[j].clear();
      }
      vector<vector<Eigen::Vector3d>> a_star_paths;
      // 【P15】改成“二分重试”：A* 失败时不再把这一段和下一段合并（越并越长、跨的障碍越多，
      //   实测两段都失败），而是从中间二分，让每半更短、更容易绕过去；
      //   只有短到 out-first <= 1 仍失败，才保留为“无方向”段（后面由障碍法线兜底）。
      {
        vector<std::pair<int, int>> queue(segment_ids.begin(), segment_ids.end());
        vector<std::pair<int, int>> resolved;
        a_star_paths.clear();
        a_star_paths.reserve(queue.size());
        size_t head = 0;
        int guard = 0, split_cnt = 0;
        while (head < queue.size() && guard++ < 400)
        {
          const std::pair<int, int> seg = queue[head++];
          const Eigen::Vector3d in(cps_.points.col(seg.first)), out(cps_.points.col(seg.second));
          a_star_->setDiagContext(diag_rid_, seg.first, diag_verbose_);
          const ASTAR_RET ret = a_star_->AstarSearch(grid_map_->getResolution(), in, out);
          if (ret != ASTAR_RET::SUCCESS)
          {
            // 【诊断】A* 失败一次打全：类型 / 段号 / 段长 / 两端坐标 / 两端是否在膨胀区(1=障碍 0=空 -1=出图)
            RCLCPP_WARN(logger_,
                "[A-star FAIL] type=%s seg(in_id=%d,out_id=%d) len=%.2fm | in=(%.2f,%.2f,%.2f) occ_in=%d | "
                "out=(%.2f,%.2f,%.2f) occ_out=%d adj_s=%.2fm adj_e=%.2fm rid=%llu",
                replanFailureToString(ret == ASTAR_RET::INIT_ERR ? ReplanFailure::ASTAR_INIT_ERR
                                                                 : ReplanFailure::ASTAR_NO_PATH),
                seg.first, seg.second, (out - in).norm(),
                in.x(), in.y(), in.z(),
                grid_map_->getInflateOccupancy(in, estimateControlPointYaw(cps_.points, seg.first)),
                out.x(), out.y(), out.z(),
                grid_map_->getInflateOccupancy(out, estimateControlPointYaw(cps_.points, seg.second)),
                a_star_->getLastStartAdjust(), a_star_->getLastEndAdjust(),
                static_cast<unsigned long long>(diag_rid_));
          }
          vector<Eigen::Vector3d> path;
          if (ret == ASTAR_RET::SUCCESS)
            path = a_star_->getPath();
          const bool got_path = (ret == ASTAR_RET::SUCCESS && path.size() >= 2);

          if (!got_path && seg.second - seg.first >= 2) // 还够长 → 二分重试
          {
            const int mid = (seg.first + seg.second) / 2;
            queue.push_back(std::make_pair(seg.first, mid));
            queue.push_back(std::make_pair(mid, seg.second));
            if (++split_cnt % 10 == 1)
              RCLCPP_WARN(logger_,
                          "[opt] event=astar_split rid=%llu seg=(%d,%d) mid=%d splits=%d",
                          static_cast<unsigned long long>(diag_rid_), seg.first, seg.second, mid, split_cnt);
            continue;
          }
          if (!got_path)
            RCLCPP_WARN(logger_,
                        "[opt] event=astar_no_path rid=%llu seg=(%d,%d)",
                        static_cast<unsigned long long>(diag_rid_), seg.first, seg.second);
          resolved.push_back(seg);
          a_star_paths.push_back(got_path ? path : vector<Eigen::Vector3d>());
        }
        segment_ids = resolved;
      }

      /*** Assign parameters to each segment ***/
      for (size_t i = 0; i < segment_ids.size(); ++i)
      {
        if (i >= a_star_paths.size() || a_star_paths[i].size() < 2)
        {
          // 【P15】没有 A* 路径 → 用“障碍面 + 外法线”兜底给出推出方向（同一套语义）
          if (rebound_fallback_enable_)
            synthesizeReboundFromObstacle(segment_ids[i]);
          RCLCPP_WARN(logger_,
                      "Skip invalid A-star path while assigning rebound directions");
          continue;
        }

        // step 1~3：逐点求交 → 采样到障碍表面 → 把方向向两侧传播。
        //   统一由 assignReboundDirections() 实现：它与 initControlPoints() 是同一套几何
        //   逻辑，但把“逐点门控 / 单一真相 / 传播种子”写死在一处，避免两份实现再次漂移。
        const int seed = assignReboundDirections(segment_ids[i].first,
                                                 segment_ids[i].second,
                                                 a_star_paths[i]);
        if (seed < 0)
          RCLCPP_WARN(logger_,
                      "[opt] event=rebound_direction_failed rid=%llu seg=(%d,%d)",
                      static_cast<unsigned long long>(diag_rid_),
                      segment_ids[i].first, segment_ids[i].second);
        if (rebound_fallback_enable_)
          synthesizeReboundFromObstacle(segment_ids[i]);
      }

      // 告诉 L-BFGS：方向已更新，请中止这一轮、从头重新优化
      force_stop_type_ = STOP_FOR_REBOUND;
      return true;
    }

    // 没有发现新碰撞 → 不打断优化
    return false;
  }

// 【对外入口 1】Rebound 优化：调用 rebound_optimize() 并把结果写回 optimal_points。
  bool BsplineOptimizer::BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts)
  {
    // 【对外入口 1】先保存时间间隔
    setBsplineInterval(ts);

    // 执行 Rebound 优化
    bool flag_success = rebound_optimize();

    // 把优化后的控制点交还给调用者
    optimal_points = cps_.points;

    return flag_success;
  }

// 【对外入口 2】Refine 优化：时间拉长后的细化，调用 refine_optimize()。
  bool BsplineOptimizer::BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points, const double ts, Eigen::MatrixXd &optimal_points)
  {

    // 【对外入口 2】Refine：先接收控制点与时间间隔
    setControlPoints(init_points);
    setBsplineInterval(ts);

    bool flag_success = refine_optimize();

    optimal_points = cps_.points;

    return flag_success;
  }

// 失败调试采样：沿 B 样条按固定步长采样，记录曲线和真正碰撞的采样点。
//   只做可视化/复盘，不参与任何规划决策。
  void BsplineOptimizer::captureFailureDebug(const Eigen::MatrixXd &initial_cps)
  {
    if (!failure_debug_enable_)
      return;

    failure_debug_.valid = false;
    failure_debug_.initial_cps = initial_cps;
    failure_debug_.final_cps = cps_.points;
    failure_debug_.initial_curve.clear();
    failure_debug_.final_curve.clear();
    failure_debug_.initial_collision_samples.clear();
    failure_debug_.final_collision_samples.clear();

    auto sample = [&](const Eigen::MatrixXd &cps,
                      std::vector<Eigen::Vector3d> &curve,
                      std::vector<Eigen::Vector3d> &hits) {
      if (!grid_map_ || cps.cols() < order_ + 1)
        return;
      UniformBspline traj(cps, order_, bspline_interval_);
      traj.setLogger(logger_);
      double tm = 0.0, tmp = 0.0;
      if (!traj.getTimeSpan(tm, tmp) || tmp - tm < 1e-6)
        return;
      constexpr double dt = 0.05;
      for (double t = tm; t <= tmp + 1e-6; t += dt)
      {
        const double tc = std::min(t, tmp);
        const Eigen::Vector3d pos = traj.evaluateDeBoorT(tc);
        const Eigen::Vector3d pos_next =
            traj.evaluateDeBoorT(std::min(tc + dt, tmp));
        curve.push_back(pos);
        if (grid_map_->getInflateOccupancy(pos, estimateSegmentYaw(pos, pos_next)) != 0)
          hits.push_back(pos);
      }
    };

    sample(initial_cps, failure_debug_.initial_curve,
           failure_debug_.initial_collision_samples);
    sample(cps_.points, failure_debug_.final_curve,
           failure_debug_.final_collision_samples);
    failure_debug_.valid = true;
  }

// Rebound 求解流程：
//   1. 把控制点拉直成一维数组（L-BFGS 只认一维数组）
//   2. 配置 L-BFGS 参数并求解（回调是 costFunctionRebound）
//   3. 解完后再检查一次碰撞：若还撞就加倍避障权重、重启（最多 3 次）
// ==========================================================================
  bool BsplineOptimizer::rebound_optimize()
  {
    // 保存本次优化的初始控制点（即失败那次的初始猜测），供失败时采样。
    const Eigen::MatrixXd initial_cps = cps_.points;
    failure_debug_.valid = false;
    failure_debug_.rid = diag_rid_;
    failure_debug_.ts = bspline_interval_;
    failure_debug_.order = order_;

    last_failure_ = ReplanFailure::NONE;
    // 迭代计数清零
    iter_num_ = 0;
    // 只优化中间的控制点：首尾各留下 order_ 个不动（保证边界约束不被破坏）
    int start_id = order_;
    int end_id = this->cps_.size - order_;
    // 变量个数 = 控制点个数 × 3（每个点有 x/y/z 三个分量）
    variable_num_ = 3 * (end_id - start_id);
    double final_cost;

    auto t0 = std::chrono::steady_clock::now();
    auto t1 = t0;
    auto t2 = t0;
    // restart_nums：重启次数；rebound_times：因发现新障碍而中断的次数
    int restart_nums = 0, rebound_times = 0;
    // 【P20】前几个固定控制点被占用时的有限重试次数
    int first_cp_escape_tries = 0;
    bool flag_force_return, flag_occ, success;
    // 避障权重（重启时会翻倍，所以单独用一个变量）
    new_lambda2_ = lambda2_;
    // 碰撞控制点 z 直接抬升：只改 z，找到同 XY 上方第一个满足净空的自由点。
    auto liftCollidingControlPoints = [&]() {
      int lifted = 0;
      for (int j = 1; j < static_cast<int>(cps_.points.cols()); ++j)
      {
        const double yaw = estimateControlPointYaw(cps_.points, j);
        if (grid_map_->getInflateOccupancy(cps_.points.col(j), yaw) == 0)
          continue;
        const double old_z = cps_.points(2, j);
        const double trend = (j + 1 < static_cast<int>(cps_.points.cols()))
                                 ? cps_.points(2, j + 1) - cps_.points(2, j - 1)
                                 : 0.0;
        auto findVertTarget = [&](double dir, double &target) -> bool {
          int first_free = -1;
          for (int k = 1; k <= 40; ++k)
          {
            const Eigen::Vector3d cand = cps_.points.col(j) + Eigen::Vector3d(0, 0, dir * k * grid_map_->getResolution());
            if (grid_map_->getInflateOccupancy(cand, yaw) == 0)
            {
              if (first_free < 0) first_free = k;
              if ((k - (first_free - 1)) * grid_map_->getResolution() + 1e-9 < cps_.clearance + 0.10)
                continue;
              target = cand.z() + dir * 0.05;
              return true;
            }
          }
          return false;
        };
        double up_z = old_z, down_z = old_z;
        const bool up_ok = findVertTarget(1.0, up_z);
        const bool down_ok = findVertTarget(-1.0, down_z);
        double target_z = old_z;
        const char *dir_name = "none";
        if (trend > 0.02 && up_ok) { target_z = up_z; dir_name = "up"; }
        else if (trend < -0.02 && down_ok) { target_z = down_z; dir_name = "down"; }
        else if (up_ok && (!down_ok || std::abs(up_z - old_z) <= std::abs(down_z - old_z))) { target_z = up_z; dir_name = "up"; }
        else if (down_ok) { target_z = down_z; dir_name = "down"; }
        if (std::abs(target_z - old_z) > 1e-3 && std::abs(target_z - old_z) < 0.45)
        {
          cps_.points(2, j) = target_z;
          ++lifted;
          RCLCPP_WARN(logger_, "[opt] event=cp_z_lift rid=%llu cp=%d dir=%s from_z=%.2f to_z=%.2f trend=%.2f",
                      static_cast<unsigned long long>(diag_rid_), j, dir_name, old_z, target_z, trend);
        }
      }
      return lifted;
    };
    // 最多重启 3 次
    constexpr int MAX_RESART_NUMS_SET = 3;
    // 外层循环：优化 → 检查 → 必要时重启
    do
    {
      /* ---------- prepare ---------- */
      // 每轮开始时把“最优代价”重置为无穷大
      min_cost_ = std::numeric_limits<double>::max();
      iter_num_ = 0;
      flag_force_return = false;
      flag_occ = false;
      success = false;
      bool first_cp_retry = false;

      // 把控制点从矩阵“拉直”成一维数组（L-BFGS 只认一维数组）
      std::vector<double> q(variable_num_);
      memcpy(q.data(), cps_.points.data() + 3 * start_id, variable_num_ * sizeof(double));

      // 配置 L-BFGS：记忆 16 步、最多 200 次迭代、梯度阈值 0.01
      lbfgs::lbfgs_parameter_t lbfgs_params;
      lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
      lbfgs_params.mem_size = 16;
      lbfgs_params.max_iterations = 200;
      lbfgs_params.g_epsilon = 0.01;

      /* ---------- optimize ---------- */
      t1 = std::chrono::steady_clock::now();
      // 开始求解：L-BFGS 每走一步都会回调 costFunctionRebound 来要代价和梯度
      int result = lbfgs::lbfgs_optimize(variable_num_, q.data(), &final_cost, BsplineOptimizer::costFunctionRebound, NULL, BsplineOptimizer::earlyExit, this, &lbfgs_params);
      t2 = std::chrono::steady_clock::now();
      double time_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
      double total_time_ms = std::chrono::duration<double, std::milli>(t2 - t0).count();

      /* ---------- success temporary, check collision again ---------- */
      // 求解正常结束（收敛 / 达到迭代上限 / 已是最优 / 被主动停止）
      if (result == lbfgs::LBFGS_CONVERGENCE ||
          result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
          result == lbfgs::LBFGS_ALREADY_MINIMIZED ||
          result == lbfgs::LBFGS_STOP)
      {
        //ROS_WARN("Solver error in planning!, return = %s", lbfgs::lbfgs_strerror(result));
        flag_force_return = false;

        // 用优化后的控制点重建轨迹，自己再检查一遍碰撞
        UniformBspline traj = UniformBspline(cps_.points, 3, bspline_interval_);
        traj.setLogger(logger_);
        double tm, tmp;
        traj.getTimeSpan(tm, tmp);
        double t_step = (tmp - tm) / ((traj.evaluateDeBoorT(tmp) - traj.evaluateDeBoorT(tm)).norm() / grid_map_->getResolution());
        // 只检查前 2/3（后段反正会重规划）。
        //   注意：区间是 [tm, tmp]，起点不一定是 0。写成 `tmp * 2 / 3` 会隐含
        //   "tm == 0" 的假设——当前 setUniformBspline 的节点向量从 -p*ts 开始，
        //   所以 tm 恒为 0，两种写法等价；但若轨迹被平移到非零起点、或对子区间
        //   做检查，就会漏检（tm 较大时循环一次都不跑 = 完全不查碰撞）。
        //   这里显式按"区间的 2/3"计算，不依赖 tm 的取值。
        const double t_end = tm + (tmp - tm) * 2.0 / 3.0;
        for (double t = tm; t < t_end; t += t_step) // Only check the closest 2/3 partition of the whole trajectory.
        {
          Eigen::Vector3d pos = traj.evaluateDeBoorT(t);
          Eigen::Vector3d pos_next = traj.evaluateDeBoorT(std::min(t + t_step, tmp));
          flag_occ = grid_map_->getInflateOccupancy(pos, estimateSegmentYaw(pos, pos_next));
          // 发现碰撞
          if (flag_occ)
          {
            //cout << "hit_obs, t=" << t << " P=" << traj.evaluateDeBoorT(t).transpose() << endl;

            // 如果一开头就撞 → 前几个控制点就在障碍里。
            // 【P20】先尝试直接把前 2~3 个控制点拉出膨胀层，再重跑优化；
            // 只有有限次仍失败，才判这条轨迹不可用。
            if (t <= bspline_interval_) // First 3 control points in obstacles!
            {
              RCLCPP_WARN(logger_,
                          "First three control points are in obstacles; t=%.3f rid=%llu "
                          "pitch=%.1fdeg roll=%.1fdeg "
                          "cp1=(%.2f,%.2f,%.2f) cp2=(%.2f,%.2f,%.2f) cp3=(%.2f,%.2f,%.2f) cp4=(%.2f,%.2f,%.2f)",
                          t, static_cast<unsigned long long>(diag_rid_),
                          grid_map_->getBodyPitch() * 180.0 / M_PI,
                          grid_map_->getBodyRoll() * 180.0 / M_PI,
                          cps_.points(0,1), cps_.points(1,1), cps_.points(2,1),
                          cps_.points(0,2), cps_.points(1,2), cps_.points(2,2),
                          cps_.points(0,3), cps_.points(1,3), cps_.points(2,3),
                          cps_.points(0,4), cps_.points(1,4), cps_.points(2,4));

              if (first_cp_escape_tries < 3 && pullFirstControlPointsOut(3))
              {
                ++first_cp_escape_tries;
                first_cp_retry = true;
                RCLCPP_WARN(logger_,
                            "[opt] event=first_cp_escape_retry rid=%llu tries=%d/3",
                            static_cast<unsigned long long>(diag_rid_), first_cp_escape_tries);
                break;
              }

              if (last_failure_ == ReplanFailure::NONE) last_failure_ = ReplanFailure::START_IN_OBSTACLE;
              captureFailureDebug(initial_cps);
              return false;
            }

            // 否则跳出检查，走下面的“重启”流程
            break;
          }
        }

        if (first_cp_retry)
        {
          flag_force_return = true;
          force_stop_type_ = STOP_FOR_REBOUND;
          ++rebound_times;
          continue;
        }

        // 全程没有碰撞 → 这次优化成功
        if (!flag_occ)
        {
          RCLCPP_DEBUG(logger_,
                      "[diag] rid=%llu stage=opt event=lbfgs_done iter=%d time_ms=%.3f total_ms=%.3f cost=%.3f",
                      static_cast<unsigned long long>(diag_rid_), iter_num_, time_ms, total_time_ms, final_cost);
          // 标记成功
          success = true;
        }
        else // restart
        {
          // 还撞 → 重启：重新计算脱困方向，并把避障权重翻倍
          restart_nums++;
          liftCollidingControlPoints();
          initControlPoints(cps_.points, false);
          // 避障权重翻倍（逼优化器更重视避障）
          new_lambda2_ *= 2;

          RCLCPP_DEBUG(logger_,
                          "[diag] rid=%llu stage=opt event=lbfgs_restart iter=%d time_ms=%.3f",
                          static_cast<unsigned long long>(diag_rid_), iter_num_, time_ms);
        }
      }
      // 被“提前退出”打断 → 说明优化中途发现了新障碍
      else if (result == lbfgs::LBFGSERR_CANCELED)
      {
        flag_force_return = true;
        // 记录一次中断
        rebound_times++;
        RCLCPP_DEBUG(logger_,
                    "[diag] rid=%llu stage=opt event=lbfgs_rebound iter=%d time_ms=%.3f",
                    static_cast<unsigned long long>(diag_rid_), iter_num_, time_ms);
      }
      else
      {
        // 其它求解错误 → 打警告并放弃本次规划
        RCLCPP_WARN(logger_,
                    "Solver error. Return=%d, %s; skip this plan", result, lbfgs::lbfgs_strerror(result));
        if (last_failure_ == ReplanFailure::NONE) last_failure_ = ReplanFailure::OPTIMIZE_FAILED;
        // while (ros::ok());
      }

    // 继续循环的条件：还在碰撞且重启次数没用完，或还有新障碍待处理
    } while ((flag_occ && restart_nums < MAX_RESART_NUMS_SET) ||
             (flag_force_return && force_stop_type_ == STOP_FOR_REBOUND && rebound_times <= 20));

    if (!success && last_failure_ == ReplanFailure::NONE)
      last_failure_ = ReplanFailure::OPTIMIZE_FAILED;
    if (!success)
      captureFailureDebug(initial_cps);

    return success;
  }

// Refine 求解流程：与上面类似，但用 costFunctionRefine（含贴合项），
// 并且若结果仍不安全就把贴合权重加倍再试。
  bool BsplineOptimizer::refine_optimize()
  {
    last_failure_ = ReplanFailure::NONE;
    // Refine 流程：同样只优化中间的控制点
    iter_num_ = 0;
    int start_id = order_;
    int end_id = this->cps_.points.cols() - order_;
    variable_num_ = 3 * (end_id - start_id);

    // 一维变量数组
    std::vector<double> q(variable_num_);
    double final_cost;

    // 把中间控制点拷进一维数组
    memcpy(q.data(), cps_.points.data() + 3 * start_id, variable_num_ * sizeof(double));

    // 保存原始贴合权重（退出时要还原）
    double origin_lambda4 = lambda4_;
    bool flag_safe = true;
    int iter_count = 0;
    // 首轮 + 最多 1 次重试。原实现写成 `iter_count <= 0`，而 iter_count 在
    //   循环体末尾已自增到 1，条件恒为假 —— 重试从未发生，lambda4_ 的加倍
    //   也随即被还原，等于死代码。改为按"轮数上限"判断。
    constexpr int kMaxRefineRounds = 2;
    // 循环：优化 → 检查安全性 → 不安全就把贴合权重加倍再试一次
    do
    {
      // 每轮重置：上一轮的不安全结论不能代表本轮（加倍权重后的新解可能已安全）
      flag_safe = true;
      lbfgs::lbfgs_parameter_t lbfgs_params;
      lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
      lbfgs_params.mem_size = 16;
      lbfgs_params.max_iterations = 200;
      // 这里梯度阈值更小（0.001），要求解得更精细
      lbfgs_params.g_epsilon = 0.001;

      // 用 Refine 的代价函数求解（注意没有 earlyExit 回调）
      int result = lbfgs::lbfgs_optimize(variable_num_, q.data(), &final_cost, BsplineOptimizer::costFunctionRefine, NULL, NULL, this, &lbfgs_params);
      // 求解状态检查
      if (result == lbfgs::LBFGS_CONVERGENCE ||
          result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
          result == lbfgs::LBFGS_ALREADY_MINIMIZED ||
          result == lbfgs::LBFGS_STOP)
      {
        //pass
      }
      else
      {
        RCLCPP_ERROR(logger_,
                     "Solver error while refining: return=%d, %s", result, lbfgs::lbfgs_strerror(result));
      }

      UniformBspline traj = UniformBspline(cps_.points, 3, bspline_interval_);
      traj.setLogger(logger_);
      double tm, tmp;
      traj.getTimeSpan(tm, tmp);
      double t_step = (tmp - tm) / ((traj.evaluateDeBoorT(tmp) - traj.evaluateDeBoorT(tm)).norm() / grid_map_->getResolution()); // Step size is defined as the maximum size that can passes through every grid.
      // 同样只检查前 2/3 有没有碰撞（同上：按区间算，不假设 tm == 0）
      const double t_end = tm + (tmp - tm) * 2.0 / 3.0;
      for (double t = tm; t < t_end; t += t_step)
      {
        Eigen::Vector3d pos = traj.evaluateDeBoorT(t);
        Eigen::Vector3d pos_next = traj.evaluateDeBoorT(std::min(t + t_step, tmp));
        // 撞了 → 判定为不安全
        if (grid_map_->getInflateOccupancy(pos, estimateSegmentYaw(pos, pos_next)))
        {
          // cout << "Refined traj hit_obs, t=" << t << " P=" << traj.evaluateDeBoorT(t).transpose() << endl;

          Eigen::MatrixXd ref_pts(ref_pts_.size(), 3);
          for (size_t i = 0; i < ref_pts_.size(); i++)
          {
            ref_pts.row(i) = ref_pts_[i].transpose();
          }

          // 标记不安全（下面会把贴合权重加倍，再试一轮）
          flag_safe = false;
          break;
        }
      }

      iter_count++;
      if (!flag_safe)
      {
        // 贴合权重翻倍：逼优化器更贴回参考轨迹，避免为满足可行性而甩进障碍
        lambda4_ *= 2;
        RCLCPP_DEBUG(logger_,
                     "[opt] event=refine_unsafe_retry rid=%llu round=%d/%d lambda4=%.3f",
                     static_cast<unsigned long long>(diag_rid_), iter_count,
                     kMaxRefineRounds, lambda4_);
      }
    // 不安全且还有重试额度 → 再来一轮（本轮用加倍后的 lambda4）
    } while (!flag_safe && iter_count < kMaxRefineRounds);

    // 记录实际走过的轮数：1=首轮即安全，2=首轮不安全、用加倍权重重试过
    last_refine_rounds_ = iter_count;

    // 【verify-cf41b32】反事实观测。
    //   旧实现的循环条件是 `while(!flag_safe && iter_count <= 0)`，而 iter_count
    //   在判断前已自增到 1，条件恒假 —— 重试从未发生，轮数恒为 1。
    //   所以这里把"旧实现会走几轮"作为常量 1 一并打出：
    //     retries_now > 0  → 新实现确实重试了；旧实现在此输入下会直接放弃
    //     retries_now == 0 → 该输入首轮即安全，新旧行为不可区分
    //   triggered 与 retries_now 同义，单独给出便于 grep。
    const int retries_now = std::max(0, last_refine_rounds_ - 1);
    const int old_impl_rounds = 1;
    if (retries_now > 0)
      RCLCPP_WARN(logger_,
                  "[verify-cf41b32] event=refine_done rounds=%d old_impl_rounds=%d "
                  "retries_now=%d safe_final=%d triggered=1",
                  last_refine_rounds_, old_impl_rounds, retries_now,
                  static_cast<int>(flag_safe));
    else
      RCLCPP_WARN(logger_,
                   "[verify-cf41b32] event=refine_done rounds=%d old_impl_rounds=%d "
                   "retries_now=%d safe_final=%d triggered=0",
                   last_refine_rounds_, old_impl_rounds, retries_now,
                   static_cast<int>(flag_safe));

    // 只有真的没救回来才算失败原因；重试成功时不能留下 REFINE_UNSAFE
    if (!flag_safe)
      last_failure_ = ReplanFailure::REFINE_UNSAFE;

    // 还原贴合权重，避免影响下一次调用
    lambda4_ = origin_lambda4;

    //cout << "iter_num_=" << iter_num_ << endl;

    // 返回“是否安全”
    return flag_safe;
  }

// 【代价汇总（Rebound）】把上面四项按权重相加：
//   f = λ1·平滑 + λ2·避障 + λ3·可行性
// 并把 z 方向的梯度清零（只优化水平面）。
  void BsplineOptimizer::combineCostRebound(const double *x, double *grad, double &f_combine, const int n)
  {

    // 【代价汇总（Rebound）】先把一维数组 x 还原回控制点矩阵
    memcpy(cps_.points.data() + 3 * order_, x, n * sizeof(x[0]));

    /* ---------- evaluate cost and gradient ---------- */
    double f_smoothness, f_distance, f_feasibility;

    // 三个代价项各自的梯度矩阵（都先清零）
    Eigen::MatrixXd g_smoothness = Eigen::MatrixXd::Zero(3, cps_.size);
    Eigen::MatrixXd g_distance = Eigen::MatrixXd::Zero(3, cps_.size);
    Eigen::MatrixXd g_feasibility = Eigen::MatrixXd::Zero(3, cps_.size);

    // 分别计算三项代价：平滑、避障、可行性
    calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness);
    calcDistanceCostRebound(cps_.points, f_distance, g_distance, iter_num_, f_smoothness);
    calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility);

    // 总代价 = λ1·平滑 + λ2·避障 + λ3·可行性
    f_combine = lambda1_ * f_smoothness + new_lambda2_ * f_distance + lambda3_ * f_feasibility;
    //printf("origin %f %f %f %f\n", f_smoothness, f_distance, f_feasibility, f_combine);

    // 总梯度 = 三项梯度按同样权重加权相加
    Eigen::MatrixXd grad_3D = lambda1_ * g_smoothness + new_lambda2_ * g_distance +
                              lambda3_ * g_feasibility;
    // 【关键】把 z 方向的梯度清零 —— 只优化水平面（四足走平地，高度另行处理）
    grad_3D.row(2).setZero();
    // 把梯度压回一维数组，交回给 L-BFGS
    memcpy(grad, grad_3D.data() + 3 * order_, n * sizeof(grad[0]));
  }

// 【代价汇总（Refine）】把权重换成：
//   f = λ1·平滑 + λ4·贴合 + λ3·可行性
  void BsplineOptimizer::combineCostRefine(const double *x, double *grad, double &f_combine, const int n)
  {

    // 【代价汇总（Refine）】同样先把控制点还原
    memcpy(cps_.points.data() + 3 * order_, x, n * sizeof(x[0]));

    /* ---------- evaluate cost and gradient ---------- */
    double f_smoothness, f_fitness, f_feasibility;

    // 三项梯度矩阵：平滑、贴合、可行性
    Eigen::MatrixXd g_smoothness = Eigen::MatrixXd::Zero(3, cps_.points.cols());
    Eigen::MatrixXd g_fitness = Eigen::MatrixXd::Zero(3, cps_.points.cols());
    Eigen::MatrixXd g_feasibility = Eigen::MatrixXd::Zero(3, cps_.points.cols());

    //time_satrt = ros::Time::now();

    // 分别计算三项代价
    calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness);
    calcFitnessCost(cps_.points, f_fitness, g_fitness);
    calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility);

    /* ---------- convert to solver format...---------- */
    // 总代价 = λ1·平滑 + λ4·贴合 + λ3·可行性（注意这里换成了“贴合项”）
    f_combine = lambda1_ * f_smoothness + lambda4_ * f_fitness + lambda3_ * f_feasibility;
    // printf("origin %f %f %f %f\n", f_smoothness, f_fitness, f_feasibility, f_combine);

    // 总梯度同理加权相加
    Eigen::MatrixXd grad_3D = lambda1_ * g_smoothness + lambda4_ * g_fitness +
                              lambda3_ * g_feasibility;
    // 同样把 z 方向梯度清零
    grad_3D.row(2).setZero();
    memcpy(grad, grad_3D.data() + 3 * order_, n * sizeof(grad[0]));
  }

} // namespace scan_planner
