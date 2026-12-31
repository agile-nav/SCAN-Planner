// ============================================================================
// 文件：include/plan_manage/planner_manager.h
//
// 【这个文件是干什么的】
//   定义“规划总管”类 SCANPlannerManager（可以理解成一位项目经理）。
//   它自己不实现算法细节，而是把各个算法模块按顺序串起来调用：
//       前端搜索(A*) → B样条拟合 → 后端优化(L-BFGS) → 时间重分配
//
// 【头文件(.h) 和源文件(.cpp) 的分工】
//   .h 只写“有哪些成员变量、有哪些函数、函数长什么样”，这叫【声明】；
//   真正干活的代码写在 planner_manager.cpp 里，这叫【实现】。
//   想知道某个函数具体怎么算的，就去找同名函数的实现。
//
// 【它管着哪些东西】（对应下面 public 的成员变量）
//   pp_          一堆物理限制参数（最大速度/加速度/加加速度……）
//   local_data_  当前正在执行的“局部轨迹”（真正被机器人执行的）
//   global_data_ 从起点到终点的“全局参考轨迹”（大方向）
//   grid_map_    栅格地图，用来判断哪里能走、哪里有障碍
// ============================================================================
#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <stdlib.h>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>
#include <plan_env/grid_map.h>
#include <plan_env/replan_failure.h>
#include <plan_manage/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/planning_visualization.h>
#include <visualization_msgs/msg/marker_array.hpp>

namespace scan_planner
{

  // 初始路径候选来源。
  // FSM 每次显式指定一种，manager 不再靠多个布尔开关猜测优先级。
  enum class ReplanInitMode
  {
    kReuse = 0,   // 复用当前局部轨迹的剩余段
    kGuide = 1,   // 从当前全局参考轨迹构造 guide（采样失败即失败，由 FSM 尝试 random）
    kRandom = 2   // 独立随机 XY 初始路径，z 使用当前全局参考高度
  };

  inline const char *replanInitModeName(ReplanInitMode mode)
  {
    switch (mode)
    {
    case ReplanInitMode::kReuse:
      return "reuse";
    case ReplanInitMode::kGuide:
      return "guide";
    case ReplanInitMode::kRandom:
      return "random";
    }
    return "unknown";
  }

  // FSM 一次 replan 候选顺序：reuse 可用时最先，其后 guide，最后 random。
  // 用 pure helper 固定顺序，避免 future 的开关组合再次让 random 被 guide 抢占。
  inline std::vector<ReplanInitMode> replanCandidateOrder(bool allow_reuse)
  {
    std::vector<ReplanInitMode> order;
    if (allow_reuse)
      order.push_back(ReplanInitMode::kReuse);
    order.push_back(ReplanInitMode::kGuide);
    order.push_back(ReplanInitMode::kRandom);
    return order;
  }

  // Fast Planner Manager
  // Key algorithms of mapping and planning are called

  // 规划总管：把 前端搜索 → B样条拟合 → 后端优化 → 时间重分配 串成一条流水线。
  class SCANPlannerManager
  {
    // SECTION stable
  public:
    SCANPlannerManager();
    ~SCANPlannerManager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /* main planning interface */
    // 【核心函数】重新规划一条局部轨迹（replan = 重新规划）。
    // 输入：起点位置/速度/加速度、局部目标位置/速度，以及本轮的初始路径候选来源。
    // 返回：true 表示成功（随后会把这条轨迹发出去），false 表示失败。
    bool reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                       Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, ReplanInitMode init_mode,
                       bool anchor_initial_path_to_start = false);
    // 紧急停止：把轨迹收缩成一个“停在原地”的点（原地刹住）。
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    // 规划“全局轨迹”：给定起点和终点，生成一条大方向轨迹（用多项式表示）。
    bool planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                        const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);
    // 同上，但中间要依次经过若干“途经点(waypoints)”。
    bool planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                 const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
                                 GlobalPathTiming *timing = nullptr);
    // 全局参考来自外部 /global_path（true）还是本地 planGlobalTraj（false）。
    void setGlobalReferenceFromExternal(bool value) { global_reference_from_external_ = value; }
    // mode3 guide 使用实际 odom 起点、投影前方 M 和参考段混合的生成器；
    // 不再经过 A* merge 连接，也不是从参考投影直接开始。
    void setReferenceGuideMode(bool enabled) { reference_guide_mode_ = enabled; }

    // 初始化：读参数、建地图、创建优化器。由状态机在程序启动时调用一次。
    void initPlanModules(rclcpp::Node *node, PlanningVisualization::Ptr vis = nullptr);

    // 【地形速度】运行时速度/加速度限制。
    //   base_max_* 是启动时从 YAML 读到的基准值（不会被覆盖）；
    //   setRuntimeLimits() 只会把当前值往小调，绝不会超过基准值。
    //   规划器内部所有 `pp_.max_vel_/max_acc_` 的使用会自动跟随当前值。
    void setRuntimeLimits(double max_vel, double max_acc);
    double baseMaxVel() const { return base_max_vel_; }
    double baseMaxAcc() const { return base_max_acc_; }
    double currentMaxVel() const { return pp_.max_vel_; }
    double currentMaxAcc() const { return pp_.max_acc_; }


    // ↓↓↓ 下面是 public 数据，状态机会直接访问 ↓↓↓
    PlanParameters pp_;
    LocalTrajData local_data_;
    GlobalTrajData global_data_;
    GridMap::Ptr grid_map_;

    // 全局轨迹存储在参考系中；局部规划使用世界系，采样引导点前需要这个变换。
    void setReferenceTransform(const Eigen::Isometry3d &reference_to_world)
    {
      reference_to_world_ = reference_to_world;
    }

    // 最近一次 reboundReplan 失败的原因
    ReplanFailure lastFailureReason() const { return last_failure_; }
    // 把实际起点按 XY 投影到全局参考；t_start 为参考时间参数，projection 为
    // world 系投影点。用于 mode3 新 guide 选前方 M。
    bool projectStartToReferenceXY(const Eigen::Vector3d &start,
                                   double &t_start,
                                   Eigen::Vector3d &projection);
    void setDiagContext(uint64_t rid, bool verbose) {
      diag_rid_ = rid; diag_verbose_ = verbose;
      if (bspline_optimizer_rebound_) bspline_optimizer_rebound_->setDiagContext(rid, verbose);
    }

  private:
    rclcpp::Node *node_{nullptr};
    // 对全局参考点列做预算内保形重采样（见 reference_path_utils.h）。
    //   source 只用于日志；max_points==0 或点数已在预算内时原样返回。
    bool resampleGlobalPath(std::vector<Eigen::Vector3d> &points, const char *source);
    /* main planning algorithms & modules */
    // 可视化对象：负责在 RViz 里把轨迹、目标点画出来
    PlanningVisualization::Ptr visualization_;

    // B 样条优化器：真正负责“算出平滑轨迹”的工具
    BsplineOptimizer::Ptr bspline_optimizer_rebound_;

    // 失败调试：只在 optimization.failure_debug=true 且重规划失败时发布
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr failure_debug_pub_;
    bool failure_debug_enable_{false};
    void publishFailureDebug(const FailureDebug &debug);

    // 连续失败了几次（用来做退避策略和随机重试）
    int continuous_failures_count_{0};

    // 启动时读到的物理限制基准值；运行时的地形限速只在它下面做“往小调”。
    double base_max_vel_{-1.0};
    double base_max_acc_{-1.0};
    // 全局参考轨迹实现（manager.global_traj_type）与 spline 的首尾斜坡长度。
    bool global_traj_use_spline_{false};
    double global_traj_ramp_length_{1.0};
    bool global_reference_from_external_{false};
    // current navi_mode 是否为外部全局参考路径模式（mode3）。
    // 只用它选择 mode3 的 guide 起点连接方式，不用于按 FSM 状态做分支。
    bool reference_guide_mode_{false};

    // 最近一次 reboundReplan 失败的原因（供状态话题使用）
    ReplanFailure last_failure_{ReplanFailure::NONE};
    uint64_t diag_rid_{0};
    bool diag_verbose_{false};
    Eigen::Isometry3d reference_to_world_{Eigen::Isometry3d::Identity()};

    // 沿全局参考轨迹采样一条从 start 附近到当前局部目标的引导路径。
    // 供“初始路径主段/剩余轨迹连接段”共用。
    //   anchor_initial_path_to_start=true：初始路径首点强制取 start（恢复时
    //   当前 odom/起点），不再只从参考路径投影点开始，保证连接段进入规划。
    bool sampleGlobalGuidePath(const Eigen::Vector3d &start, double ts,
                               std::vector<Eigen::Vector3d> &points,
                               bool anchor_initial_path_to_start = false);
    // mode3：实际 odom 起点 → 投影；在投影前方选普通参考点 M；
    // 把 [P, M] 的参考点按权重向实际起点偏移；M 之后接原参考到尾点。
    // 不在这里做 A* merge 目标选择；整条点集随后统一进入 B 样条
    // 碰撞检查、Rebound A* 和优化。
    bool sampleForwardBlendedGuide(const Eigen::Vector3d &start, double ts,
                                   std::vector<Eigen::Vector3d> &points);
    // 从参考投影到局部目标按空间步长采样纯参考点列 [P, ..., target]。
    bool sampleReferenceGuideBetween(double t_start, double t_target,
                                     std::vector<Eigen::Vector3d> &points);
    // 为 A* 构造当前局部视野的参考高度折线（world 系、raw z、无起点混合），
    // 并在每次重规划前刷新到 A*；同时保存为 current_height_reference_
    // 供 random 初始路径的 z 参考复用。失败时清空，绝不沿用上一轮。
    bool updateAStarHeightReference(const Eigen::Vector3d &start);
    // 最近一次重规划使用的当前局部高度参考（world 系），由上面的函数刷新。
    std::vector<Eigen::Vector3d> current_height_reference_;
    // 把刚算出来的轨迹记录进 local_data_（开始时间、时长、轨迹本体等）
    void updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now);
    // 检查轨迹的速度/加速度有没有超出物理限制（超了说明这条轨迹不安全）
    bool checkDynamicFeasibility(UniformBspline position_traj);

    // 重新分配时间：轨迹超速/超加速度时，把时间拉长，让同样的位移慢慢走完
    void reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio, Eigen::MatrixXd &ctrl_pts, double &dt,
                        double &time_inc);

    // 在“重新分配时间”之后再做一次小优化，让轨迹更平滑、更贴合原轨迹
    bool refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points);

    // 【单测】允许 gtest 访问规划器内部状态，构造/驱动单测。
    friend class SCANPlannerManagerTestAccess;
    // !SECTION stable

    // SECTION developing

  public:
    // 智能指针别名：外部用它来持有并自动释放本对象
    typedef unique_ptr<SCANPlannerManager> Ptr;

    // !SECTION
  };
} // namespace scan_planner

#endif
