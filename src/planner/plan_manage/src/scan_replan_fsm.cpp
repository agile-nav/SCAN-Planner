
// ============================================================================
// 文件：src/planner/plan_manage/src/scan_replan_fsm.cpp
//
// 【这个文件是干什么的】
//   状态机 SCANReplanFSM 的全部实现代码（头文件里只是声明）。
//   状态机就是程序的大脑：它每 10 毫秒醒一次，看看当前处于哪个阶段，
//   然后执行那个阶段该做的事。
//
// 【最重要的一句话】
//   想看懂整个规划程序，看懂 execFSMCallback() 和 checkCollisionCallback()
//   这两个函数就够了，其余都是它们的辅助。
//
// 【建议阅读顺序】
//   1) init()                  —— 启动时做了什么准备
//   2) execFSMCallback()       —— 主循环：六个状态各自干什么
//   3) checkCollisionCallback()—— 怎么发现快要撞上
//   4) 其余辅助函数            —— 用到时再查
// ============================================================================
#include <plan_manage/scan_replan_fsm.h>
#include <plan_manage/reference_path_utils.h>
#include <plan_manage/reference_frame_utils.h>
#include <plan_manage/trajectory_reuse_utils.h>
#include <plan_manage/local_target_utils.h>
#include <plan_manage/task_status.h>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <limits>
#include <new>
#include <stdexcept>
#include <tf2/time.hpp>
#include <tf2/exceptions.hpp>

namespace
{
  // FSM 转换原因的名称，仅用于日志/诊断，不参与状态判定。
  const char *fsmTransitionCauseName(scan_planner::FsmTransitionCause cause)
  {
    switch (cause)
    {
    case scan_planner::FsmTransitionCause::Startup:
      return "startup";
    case scan_planner::FsmTransitionCause::TargetStart:
      return "target_start";
    case scan_planner::FsmTransitionCause::InternalProgress:
      return "internal_progress";
    case scan_planner::FsmTransitionCause::Pause:
      return "pause";
    case scan_planner::FsmTransitionCause::Resume:
      return "resume";
    case scan_planner::FsmTransitionCause::CancelStart:
      return "cancel_start";
    case scan_planner::FsmTransitionCause::CancelDone:
      return "cancel_done";
    case scan_planner::FsmTransitionCause::GoalDone:
      return "goal_done";
    case scan_planner::FsmTransitionCause::FailureDone:
      return "failure_done";
    case scan_planner::FsmTransitionCause::WaitRebuild:
      return "wait_rebuild";
    case scan_planner::FsmTransitionCause::SafetyEnter:
      return "safety_enter";
    case scan_planner::FsmTransitionCause::SafetyRecover:
      return "safety_recover";
    case scan_planner::FsmTransitionCause::Fatal:
      return "fatal";
    }
    return "unknown";
  }

  // 小工具函数：读取一个 ROS 参数。
  // 如果参数还没声明过就先声明（用给定的默认值），然后返回它的值。
  // 这样可以避免“参数不存在”导致的报错。
  template <typename T>
  T load_parameter(rclcpp::Node *node, const std::string &name, const T &default_value)
  {
    if (!node->has_parameter(name)) node->declare_parameter<T>(name, default_value);
    return node->get_parameter(name).get_value<T>();
  }

  // z 轴异常判定阈值(m)：局部目标或全局轨迹末端相对机体高度偏离超过它，
  //   就用 WARN 打一条"event=local_target_z_jump / replan_z_jump"。
  //   取值依据：正常平地行走 z 波动 < 0.2 m；四足可跨 0.30 m 台阶，
  //   留一倍余量到 0.8 m。真正出现"轨迹升到 4 m"时远超此值，必然被捕获。
  constexpr double kLocalTargetZJump = 0.8;
  // pending 路径的 TF 探测周期(s)：恢复时参考 TF 不可用会让新路径挂起等待，
  //   每拍都查 TF 太费，5Hz 足够。
  constexpr double kPendingPathCheckPeriod = 0.2;
  // resume 重建目标的最大尝试次数（10 ms 主循环每拍尝试一次，不做退避）。
  constexpr int kMaxResumeRebuildAttempts = 30;
} // namespace

namespace scan_planner
{

  // ==========================================================================
  // init()：程序启动时执行一次的全部准备工作。
  //   1. 把内部的标志位/计数器清零
  //   2. 从 YAML 参数文件读取所有配置（navi_mode、阈值、膨胀尺寸……）
  //   3. 创建可视化对象和规划总管，并让规划总管去建地图、建优化器
  //   4. 创建两个定时器（10ms 主循环 / 50ms 安全检查）
  //   5. 订阅话题：里程计、底盘冻结；再按 navi_mode 订阅目标点或外部路径
  //   6. 创建发布器：规划出的轨迹、调试数据、机器人外形
  // ==========================================================================
  void SCANReplanFSM::init(rclcpp::Node *node)
  {
    // ---------- 第1步：把所有内部状态重置为初始值 ----------
    node_ = node;
    // TF 缓冲与监听器：navi_mode=3 需要把参考坐标系下的路径换算到 world 系
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    // 航点下标从 0 开始；状态机初始状态是 INIT
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    // 这几个布尔量表示“收到过/发生过没有”：触发信号、目标、里程计、新目标
    trigger_ = false;
    have_target_ = false;
    have_odom_ = false;
    have_new_target_ = false;
    // 是否已从首帧里程计记录下目标高度
    rviz_height_ready_ = false;
    // 底盘是否正在原地转向（会暂停轨迹时钟）
    execution_frozen_ = false;
    // 自动恢复开关 / 是否需要悬停停下 / 是否正在从急停恢复
    flag_escape_emergency_ = true;
    need_hover_stop_ = false;
    fallback_stop_recovery_ = false;
    current_traj_is_final_segment_ = false;
    fallback_arc_traj_id_ = -1;
    // 连续重规划失败计数器清零
    replan_fail_count_ = 0;
    // 运行状态复位：未收到目标前不发布有效最终目标
    status_have_goal_ = false;
    status_target_valid_ = false;
    status_is_stop_ = false;
    status_goal_valid_ = false;
    status_fatal_ = false;
    status_task_failed_ = false;
    status_task_canceled_ = false;
    status_idle_required_ = false;
    have_resume_goal_ = false;
    resume_waypoints_.clear();
    global_frame_is_world_ = false;
    resetControllerArrival();
    goal_context_seq_ = 0;
    goal_context_valid_ = false;
    goal_context_initialized_ = false;
    goal_context_goal_.setZero();
    pending_goal_ = false;
    pending_path_ = false;
    resume_rebuild_pending_ = false;
    resume_rebuild_fails_ = 0;
    // 失败原因表预分配：enterFatalError() 是在 bad_alloc 的 catch 里调用的，
    //   那里不能再做新的堆分配（push_back 扩容）。
    status_reasons_.reserve(16);
    // 单发事件的粘性记录（累计值，节点生命周期内不清零）
    task_fail_events_ = 0;
    task_reached_events_ = 0;
    last_fail_reason_.clear();
    status_last_state_.clear();
    // 记录当前时间，供“冻结”逻辑计算时间差
    last_freeze_update_time_ = node_->now();
    emergency_stop_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());

    /*  fsm param  */
    // ---------- 第2步：读取全部参数（名字对应 common.yaml） ----------
    navi_mode_ = load_parameter<int>(node_, "fsm.navi_mode", -1);
    // 起点与当前位置相差超过这个距离 → 触发重规划
    replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_replan", -1.0);
    // 离终点小于这个距离 → 不必再重规划
    no_replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_no_replan", -1.0);
    // 规划视野：每次只规划前方这么远（米）
    planning_horizon_ = load_parameter<double>(node_, "fsm.planning_horizon", -1.0);
    // 预计在这个时间(秒)内会撞上障碍 → 判为紧急
    emergency_time_ = load_parameter<double>(node_, "fsm.emergency_time", 1.0);
    // 是否允许自动从急停恢复
    enable_fail_safe_ = load_parameter<bool>(node_, "fsm.fail_safe", true);
    // 连续规划失败超过这个次数 → 强制急停
    max_replan_fail_count_ = load_parameter<int>(node_, "fsm.max_replan_fail_count", 1000);
    // FSM 侧后继缺失兜底：非最终阶段剩余弧长不足安全停车距离时直接急停。
    //   该功能始终启用，不再提供关闭开关。
    fallback_stop_decel_ = load_parameter<double>(node_, "fsm.fallback_stop_decel", 1.5);
    fallback_stop_latency_ = load_parameter<double>(node_, "fsm.fallback_stop_latency", 0.2);
    fallback_stop_margin_ = load_parameter<double>(node_, "fsm.fallback_stop_margin", 0.1);
    fallback_stop_final_approach_radius_ =
        load_parameter<double>(node_, "fsm.fallback_stop_final_approach_radius", 1.0);
    fallback_stop_finish_dist_ =
        load_parameter<double>(node_, "fsm.fallback_stop_finish_dist", 0.1);
    if (!std::isfinite(fallback_stop_decel_) || fallback_stop_decel_ <= 0.0 ||
        !std::isfinite(fallback_stop_latency_) || fallback_stop_latency_ < 0.0 ||
        !std::isfinite(fallback_stop_margin_) || fallback_stop_margin_ < 0.0)
    {
      throw std::runtime_error(
          "fallback_stop_decel must be > 0 and fallback_stop_latency/margin must be >= 0");
    }
    if (!std::isfinite(fallback_stop_final_approach_radius_) ||
        fallback_stop_final_approach_radius_ < 0.0)
      fallback_stop_final_approach_radius_ = 1.0;
    if (!std::isfinite(fallback_stop_finish_dist_) || fallback_stop_finish_dist_ < 0.0)
      fallback_stop_finish_dist_ = 0.1;
    // 注：fsm.status_latch_hard_error / fsm.status_error_time 已移除。
    //   状态只由事件驱动，error 只在确定性证据下置位（见 enterFatalError）。
    // 下面几个是机器人外形尺寸（用于画自身膨胀 + 碰撞检测）
    self_inflation_z_up_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_up", 0.0);
    self_inflation_z_down_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_down", 0.0);
    self_double_cylinder_radius_ = load_parameter<double>(node_, "grid_map.double_cylinder_radius", 0.0);
    self_double_cylinder_offset_ = load_parameter<double>(node_, "grid_map.double_cylinder_offset", 0.0);
    body_height_ = load_parameter<double>(node_, "grid_map.body_height", 0.4);
    self_inflation_frame_id_ = load_parameter<std::string>(node_, "grid_map.frame_id", "world");
    // 外部使能（/motion_enabled）的初始值。默认 false，等待外部发布 true；
    //   仿真/测试由 launch 置 true，否则 FSM 不会规划。
    motion_enabled_default_ = load_parameter<bool>(node_, "fsm.motion_enabled_default", false);
    motion_enabled_ = motion_enabled_default_;
    if (!motion_enabled_)
      RCLCPP_INFO(node_->get_logger(),
                  "[fsm] event=gated reason=motion_disabled hint=\"waiting for /motion_enabled=true\"");
    reference_tf_max_age_ = load_parameter<double>(node_, "fsm.reference_tf_max_age", 0.3);
    reference_tf_grace_ = load_parameter<double>(node_, "fsm.reference_tf_grace", 0.5);
    // 跳变阈值拆成水平/垂直/偏航；旧参数仅作兼容回退。
    const double legacy_jump =
        load_parameter<double>(node_, "fsm.reference_tf_jump_translation", -1.0);
    reference_tf_jump_horizontal_ =
        load_parameter<double>(node_, "fsm.reference_tf_jump_horizontal", -1.0);
    reference_tf_jump_vertical_ =
        load_parameter<double>(node_, "fsm.reference_tf_jump_vertical", -1.0);
    reference_tf_jump_yaw_ = load_parameter<double>(node_, "fsm.reference_tf_jump_yaw_deg", 30.0) * M_PI / 180.0;
    if (reference_tf_jump_horizontal_ <= 0.0)
      reference_tf_jump_horizontal_ = legacy_jump > 0.0 ? legacy_jump : 0.5;
    if (reference_tf_jump_vertical_ <= 0.0)
      reference_tf_jump_vertical_ = legacy_jump > 0.0 ? legacy_jump : 1.0;
    if (reference_tf_max_age_ <= 0.0 || reference_tf_grace_ <= 0.0 ||
        reference_tf_jump_horizontal_ <= 0.0 || reference_tf_jump_vertical_ <= 0.0 ||
        reference_tf_jump_yaw_ <= 0.0)
      throw std::runtime_error("reference TF limits must be positive");

    // ---------- 运行状态(running/goal_reached)判定参数 ----------
    // 任务到点由控制器判断并发布 GoalArrival；FSM 只做目标/轨迹一致性校验与收尾。
    resume_goal_tol_ = load_parameter<double>(node_, "fsm.resume_goal_tol", 0.20);
    if (resume_goal_tol_ < 0.0)
      resume_goal_tol_ = 0.20;
    status_heartbeat_hz_ = load_parameter<double>(node_, "fsm.status_heartbeat_hz", 1.0);
    status_goal_change_eps_ = load_parameter<double>(node_, "fsm.status_goal_change_eps", 0.05);
    status_name_disabled_ = load_parameter<std::string>(node_, "fsm.status_name_disabled", "disabled");
    status_name_paused_ = load_parameter<std::string>(node_, "fsm.status_name_paused", "pause");
    // 收尾时是否发一条“停在原地”轨迹，让控制器立即刹停（P1）
    stop_traj_on_finish_ = load_parameter<bool>(node_, "fsm.stop_traj_on_finish", true);
    // 急停最长持续时间(秒)：超时后按 EMERGENCY_EXIT 收尾，避免任务永久 running+problem。
    emergency_stop_timeout_ = load_parameter<double>(node_, "fsm.emergency_stop_timeout", 30.0);
    if (emergency_stop_timeout_ < 0.0)
      emergency_stop_timeout_ = 0.0;
    // 轨迹时钟最多超前实测投影进度多少秒（<=0 关闭，P4）
    traj_clock_max_lead_ = load_parameter<double>(node_, "fsm.traj_clock_max_lead", 0.3);
    // 【快速验证】local_planner 式反应模式：碰撞回调内当场尝试规划。
    reactive_mode_ = load_parameter<bool>(node_, "fsm.reactive_mode", false);
    if (reactive_mode_)
      RCLCPP_WARN(node_->get_logger(),
                  "[fsm] reactive_mode=1: immediate in-callback replan");
    // 起点脱困：起点落在膨胀层里时，沿"起点→局部目标"方向最多前推的距离 [m]
    start_escape_max_offset_ = load_parameter<double>(node_, "fsm.start_escape_max_offset", 1.0);
    // [replan-geom] 节流(ms)；0=不节流
    diag_throttle_ms_ = load_parameter<int>(node_, "fsm.diag_throttle_ms", 200);
    diag_verbose_ = load_parameter<bool>(node_, "fsm.diag_verbose", false);
    global_path_timing_enable_ =
        load_parameter<bool>(node_, "fsm.global_path_timing_enable", false);
    collision_skip_from_start_ = load_parameter<double>(node_, "fsm.collision_skip_from_start", 0.0);
    diag_param_cb_ = node_->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &params) {
          for (const auto &p : params)
          {
            if (p.get_name() == "fsm.diag_verbose") diag_verbose_ = p.as_bool();
            else if (p.get_name() == "fsm.diag_throttle_ms") diag_throttle_ms_ = static_cast<int>(p.as_int());
            else if (p.get_name() == "fsm.global_path_timing_enable")
              global_path_timing_enable_ = p.as_bool();
          }
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          return result;
        });

    // ---------- 第3步：预设航点模式下，解析航点数组 ----------
    if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
    {
      // fsm.waypoints 是扁平数组，每 3 个数字组成一个航点 (x,y,z)
      const auto flat_waypoints = load_parameter<std::vector<double>>(node_, "fsm.waypoints", {});
      // 校验：不能为空，且个数必须是 3 的倍数，否则启动直接报错
      if (flat_waypoints.empty() || flat_waypoints.size() % 3 != 0)
        throw std::runtime_error("navi_mode=2 requires non-empty fsm.waypoints with x,y,z triples");
      // 航点个数 = 数字总数 / 3
      waypoint_num_ = static_cast<int>(flat_waypoints.size() / 3);
      preset_waypoints_.resize(waypoint_num_);
      // 每 3 个数字拼成一个三维航点
      for (int i = 0; i < waypoint_num_; i++)
      {
        preset_waypoints_[i] = Eigen::Vector3d(flat_waypoints[3 * i], flat_waypoints[3 * i + 1],
                                               flat_waypoints[3 * i + 2]);
      }
    }

    // ---------- 第4步：创建可视化对象与规划总管 ----------
    /* initialize main modules */
    // 可视化对象：在 RViz 里画目标点/轨迹/A* 路径
    visualization_.reset(new PlanningVisualization(node_));
    // 规划总管：真正算轨迹的对象（内部会建地图、建优化器）
    planner_manager_.reset(new SCANPlannerManager);
    planner_manager_->initPlanModules(node_, visualization_);
    // mode3 的 guide 采用实际 odom 起点、投影前方 M 和参考段混合生成整条初始轨迹。
    // 这是规划模式属性，不是某个 FSM 状态内的临时上下文。
    planner_manager_->setReferenceGuideMode(navi_mode_ == NAVI_MODE::REFERENCE_PATH);

    // 运行时限速：默认值应与启动硬顶一致；否则在启动时就直接下调到配置值。
    {
      const double initial_speed_limit =
          load_parameter<double>(node_, "fsm.speed_limit", planner_manager_->baseMaxVel());
      if (!std::isfinite(initial_speed_limit) || initial_speed_limit <= 0.0)
        throw std::runtime_error("fsm.speed_limit must be a positive finite number (m/s)");
      planner_manager_->setRuntimeLimits(initial_speed_limit,
                                        planner_manager_->baseMaxAcc());
      current_speed_limit_ = planner_manager_->currentMaxVel();
      speed_replan_pending_ = false;
    }

    /* callback */
    // ---------- 第5步：创建两个定时器 ----------
    exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                           // 10ms 定时器 → 状态机主循环 execFSMCallback
                                           std::bind(&SCANReplanFSM::execFSMCallback, this));
    safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                             // 50ms 定时器 → 碰撞安全检查 checkCollisionCallback
                                             std::bind(&SCANReplanFSM::checkCollisionCallback, this));
    // 启动自检：确认冻结信号的发布端（控制器）接上了（见 checkExecutionFrozenLink）
    startup_link_timer_ = node_->create_wall_timer(
        std::chrono::seconds(5),
        std::bind(&SCANReplanFSM::checkExecutionFrozenLink, this));
    // ---------- 第6步：订阅话题 ----------
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        // 订阅里程计：机器人真实位置/速度/姿态
        "body_pose", rclcpp::SensorDataQoS(),
        std::bind(&SCANReplanFSM::odometryCallback, this, std::placeholders::_1));
    // 订阅“底盘是否冻结”：原地转向时让规划器暂停轨迹时钟
    execution_frozen_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "planning/execution_frozen", 10,
        std::bind(&SCANReplanFSM::executionFrozenCallback, this, std::placeholders::_1));
    // 任务控制：/mission/control（"pause" 清轨迹停住 / "resume" 重建并继续 /
    //   "cancel" 清轨迹并结束任务）；命令类话题，不锁存
    // 外部使能：/motion_enabled，由 FSM 单独消费；使用默认 QoS（KEEP_LAST(10)+RELIABLE+VOLATILE，不锁存）
    //   注意：VOLATILE ⇒ 节点重启后拿不到“上一次的锁存值”，必须等发布端再次发 true。
    motion_enabled_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "motion_enabled", rclcpp::QoS(10),
        std::bind(&SCANReplanFSM::motionEnabledCallback, this, std::placeholders::_1));
    mission_control_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/mission/control", rclcpp::QoS(10).reliable(),
        std::bind(&SCANReplanFSM::missionControlCallback, this, std::placeholders::_1));
    // 控制器→FSM：最终到达确认；volatile reliable，只接收当前执行产生的确认
    goal_arrival_sub_ = node_->create_subscription<scan_planner_msgs::msg::GoalArrival>(
        "planning/goal_arrived", rclcpp::QoS(10).reliable(),
        std::bind(&SCANReplanFSM::goalArrivalCallback, this, std::placeholders::_1));
    // ---------- 第7步：创建发布器 ----------
    bspline_pub_ = node_->create_publisher<scan_planner_msgs::msg::Bspline>("planning/bspline", 10);
    // FSM→控制器：最终目标上下文；transient_local 保证控制器晚启动也能收到最近的上下文
    final_goal_pub_ = node_->create_publisher<scan_planner_msgs::msg::FinalGoal>(
        "planning/final_goal", rclcpp::QoS(1).reliable().transient_local());
    // 把当前局部轨迹也以 Path 形式发出来（navi_mode=3 用来观察参考路径跟随效果）
    local_path_pub_ = node_->create_publisher<nav_msgs::msg::Path>("local_path", 10);
    // 发布规划出的轨迹（控制器订阅它来跟踪）
    data_disp_pub_ = node_->create_publisher<scan_planner_msgs::msg::DataDisp>("planning/data_display", 100);
    // 运行时限速：控制器订阅；transient_local 让晚启动的节点也能拿到最新值。
    speed_limit_pub_ = node_->create_publisher<std_msgs::msg::Float64>(
        "planning/speed_limit", rclcpp::QoS(1).reliable().transient_local());
    // 发布调试数据（给 RViz 显示）
    self_inflation_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
        // 发布机器人外形（前后两个圆柱的 Marker）
        "self_inflation", rclcpp::QoS(1).reliable().transient_local());
    // 倾斜双圆柱 / 姿态轴线 / 角度文字（独立话题与命名空间，避免与检测窗口混淆）
    body_pose_visual_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
        "body_pose_visual", rclcpp::QoS(10).reliable().transient_local());
    // 双圆柱 marker 改由 20 Hz 定时器发布（原来挂在里程计回调里，约 100 Hz × 2 条 = 200 条/秒）。
    // RViz 的 Marker 订阅 Depth 只有 5，跟不上；队列按“保留最新”丢样本，每对里先发的
    // 前圆柱（id=0）几乎总被丢掉 —— 这就是“第一个圆柱隔很久才出现”的原因。
    self_inflation_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this]() {
      if (have_odom_)
      {
        publishSelfInflationMarker();
        publishBodyPoseVisualization();
      }
    });
    // 运行状态话题：上报任务执行状态（idle/running/goal_reached 等），用 transient_local 让后订阅者也能拿到当前状态
    status_pub_ = node_->create_publisher<std_msgs::msg::String>(
        "/local_planner/status", rclcpp::QoS(1).reliable().transient_local());
    // 诊断话题：计数器/失败分布/规划耗时，供 rqt 或仪表盘直接消费
    diagnostics_pub_ = node_->create_publisher<std_msgs::msg::String>(
        "local_planner/diagnostics", rclcpp::QoS(1).reliable().transient_local());

    start_wall_time_ = node_->now();
    last_health_log_time_ = start_wall_time_;
    last_diag_pub_time_ = start_wall_time_;
    // 启动时发布当前运行时限速，控制器不必等第一次变化。
    publishSpeedLimit();
    // 外部速度上限输入：标准 Float64、默认 QoS。
    speed_limit_input_sub_ =
        node_->create_subscription<std_msgs::msg::Float64>(
            "/local_planner/set_speed_limit", 10,
            std::bind(&SCANReplanFSM::speedLimitInputCallback, this,
                      std::placeholders::_1));

    // ---------- 第8步：按导航模式订阅对应的“目标来源” ----------
    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET)
      // 模式 1：订阅 RViz 的 2D 目标点
      goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "move_base_simple/goal", 1,
          std::bind(&SCANReplanFSM::rvizGoalCallback, this, std::placeholders::_1));
    // 模式 3：订阅外部发布的全局路径
    else if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
          "initial_path", rclcpp::QoS(1).reliable().transient_local(),
          [this](const nav_msgs::msg::Path::ConstSharedPtr &msg) { pathCallback(msg, false); });
    // 模式 2：预设航点，不需要订阅；收到第一帧里程计后自动开始
    else if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
      RCLCPP_INFO(node_->get_logger(), "Preset waypoint mode will start after the first odometry message");
    // 其它值 → 参数非法，直接抛异常退出
    else
      throw std::runtime_error("fsm.navi_mode must be 1, 2, or 3");
    // 先发布一次"无有效最终目标"的上下文，清掉控制器可能的陈旧状态。
    refreshFinalGoalContext();
    // 启动摘要：把现场最常调的生效参数集中打出来，避免排查时反复翻 YAML
    RCLCPP_INFO(node_->get_logger(),
                "[sys] event=startup navi_mode=%d horizon=%.2fm replan=%.2fm no_replan=%.2fm "
                "emergency=%.2fs max_vel=%.2fm/s max_acc=%.2fm/s2 map_res=%.2fm",
                navi_mode_, planning_horizon_, replan_thresh_, no_replan_thresh_,
                emergency_time_, planner_manager_->pp_.max_vel_, planner_manager_->pp_.max_acc_,
                planner_manager_->grid_map_->getResolution());
    RCLCPP_INFO(node_->get_logger(),
                "[sys] event=startup_recovery traj_lead=%.2fs start_escape=%.2fm "
                "diag_verbose=%d motion_enabled=%d",
                traj_clock_max_lead_, start_escape_max_offset_,
                static_cast<int>(diag_verbose_), static_cast<int>(motion_enabled_));
  }

  // 预设航点模式的入口：收到第一帧里程计后，从第一个预设航点开始规划。
  void SCANReplanFSM::planGlobalTrajbyGivenWps()
  {
    // 进程内终态：不再启动预设航点任务。
    if (status_fatal_)
      return;
    // 复制一份预设航点，作为“本轮要依次前往的航点列表”
    std::vector<Eigen::Vector3d> wps = preset_waypoints_;

    // 先把每个航点画到 RViz（显示成目标球）
    for (size_t i = 0; i < wps.size(); i++)
    {
      visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    // 激活航点列表，从第 0 个航点开始
    active_waypoints_ = wps;
    current_wp_ = 0;
    // 打开触发开关；把起点记为当前位置
    trigger_ = true;
    init_pt_ = odom_pos_;

    // 规划到第一个航点
    if (planNextWaypoint())
    {
      // 首个航点成就一个"新任务"：进入 running。
      //   后续航点由 EXEC_TRAJ 推进，不重复 arm（否则会清掉失败计数）。
      beginLogicalTask();
      armPlannerStatus();
      // 成功 → 切换到“生成新轨迹”状态
      changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::TargetStart, "TRIG");
    }
    else
    {
      // 失败 → 打错误日志（状态保持不变）
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory to first preset waypoint");
    }
  }

  // 回调：在 RViz 里点了 2D 目标点后，这里被触发（navi_mode = 1）。
  void SCANReplanFSM::rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg)
  {
    // 空消息直接忽略
    if (!msg)
      return;

    // 还没收到过里程计 → 不知道目标该放在什么高度，先忽略
    if (!rviz_height_ready_)
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore RViz goal before receiving initial body pose");
      return;
    }

    // 把单个目标点包装成“只有 1 个点的 Path”，复用统一处理函数
    auto path = std::make_shared<nav_msgs::msg::Path>();
    path->header = msg->header;
    path->poses.push_back(*msg);
    // 交给统一入口 waypointCallback 处理
    waypointCallback(path);
  }

  // 门控（未使能 / 暂停）期间收到新目标：不能规划、不能改 FSM 状态，只锁存。
  //   必须置 pending_goal_：解冻时要靠它区分"用户点了新目标"和"继续跑冻结前的旧任务"。
  //   不能用 have_target_ 判断——冻结期间旧任务还在，have_target_ 仍为 true，
  //   原来的 `if (motion_enabled_ && !have_target_ && have_resume_goal_)` 会把新目标静默丢掉。
  void SCANReplanFSM::cacheGoalWhileGated(const Eigen::Vector3d &goal_pt, const char *why)
  {
    resume_goal_pt_ = goal_pt;
    have_resume_goal_ = true;
    pending_goal_ = true;
    resume_waypoints_.clear();  // 新目标是新任务：上一个任务的 world 路径快照作废
    // 新目标不能继承上一个任务的“已降级/已截断”标记：
    //   否则 resume 后 planGlobalFromWorldGoal() 会保留旧 mission_goal_pt_，
    //   新目标必须清掉上一任务的锁存，避免沿用旧落点。
    resetMissionGoalState();
    RCLCPP_INFO(node_->get_logger(),
                "%s: goal cached (%.2f,%.2f,%.2f), not planning",
                why, goal_pt(0), goal_pt(1), goal_pt(2));
  }

  // 目标点处理的“主入口”：把目标点转成全局轨迹，并决定进入哪个状态。
  // （RViz 点选的目标会先被包装成只有 1 个点的 Path，再交给这里）
  void SCANReplanFSM::waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
  {
    // 进程内终态：只接受重启，不再受理新目标（否则仍会规划并分配内存）。
    if (status_fatal_)
      return;
    // 空消息或没有点 → 忽略
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Empty waypoint message; ignoring");
      return;
    }

    // 高度小于 -0.1 视为无效目标（RViz 点选时可能点到地面以下）
    if (msg->poses[0].pose.position.z < -0.1)
      return;

    // 目标点：x、y 用点选的坐标，高度用之前记录的目标高度
    Eigen::Vector3d new_goal(msg->poses[0].pose.position.x,
                            msg->poses[0].pose.position.y, rviz_goal_height_);

    // 【暂停/未使能期间只缓存】与 mode3 的 pathCallback 对齐：
    //   pause 时不能改 FSM 状态、不能规划；只把新目标覆盖到锁存里并置 pending，
    //   resume/解冻时按它重建（否则门控期间收到的新目标会丢失）。
    if (externally_stopped_)
    {
      cacheGoalWhileGated(new_goal, "External STOP active");
      return;
    }
    if (!motion_enabled_)
    {
      cacheGoalWhileGated(new_goal, "motion disabled");
      return;
    }

    // 正式触发：记录触发标志和起点
    RCLCPP_INFO(node_->get_logger(), "[FSM] Triggered goal at (%.2f,%.2f,%.2f)",
                odom_pos_(0), odom_pos_(1), odom_pos_(2));
    trigger_ = true;
    init_pt_ = odom_pos_;

    bool success = false;
    end_pt_ = new_goal;
    // 新目标走 mode1/2 的"自己造参考线"路径：global_data_ 一定是 world 系
    global_frame_is_world_ = true;
    resume_waypoints_.clear();
    pending_goal_ = false;  // 新目标已正式接管，门控期的 pending 到此消费
    // 在目标真正换算成功前，旧 target_valid 不可信；同时清掉旧目标的控制器确认，
    //   避免规划失败时 updatePlannerStatus 仍消费旧确认。
    invalidateTaskTarget();
    // 【降级幂等】只有"真正的新目标"才重置任务级目标状态，且必须在
    //   adjustGlobalTargetIfOccupied（会调整任务终点）之前做。
    //   原来目标级状态在 adjust 之后被无条件清零，等于把刚算出的结果（旧逻辑）
    //   全部抹掉；现在由 adjust 更新实际终点，不再依赖这些标记。
    //   障碍点 → 永远到不了，最终由连续规划失败上限进入急停。
    const bool is_new_goal = status_is_stop_ || !status_goal_valid_ ||
                             (end_pt_ - status_goal_ref_).norm() > status_goal_change_eps_;
    if (is_new_goal)
    {
      resetMissionGoalState();
      status_goal_ref_ = end_pt_;
      status_goal_valid_ = true;
    }
    // 让规划总管生成一条“从当前位置到目标”的全局轨迹
    //   先把参考系变换设为单位阵：mode1/2 的轨迹本来就在 world 系，
    //   不能沿用上一次 mode3 遗留的 reference_to_world（会有双重变换）。
    //
    // 同时把 start_pt_/start_vel_/start_acc_ 对齐到当前实测状态：
    //   adjustGlobalTargetIfOccupied() 回退终点时，
    //   内部会用 start_pt_ 重建全局轨迹；如果不更新，它会从上一个任务的
    //   起点（首次任务时甚至是 0,0,0）重建，而不是从机器人当前位置出发。
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();
    planner_manager_->setReferenceTransform(Eigen::Isometry3d::Identity());
    success = planner_manager_->planGlobalTraj(start_pt_, start_vel_, start_acc_, end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    // 全局轨迹成功后再检查：目标点是否落在障碍里
    if (success)
      success = adjustGlobalTargetIfOccupied();

    // 把目标点画到 RViz
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    // ---- 成功分支：更新标志，并在 RViz 显示全局路径 ----
    if (success)
    {

      /*** display ***/
      // 每 0.1 秒采样一个点，用来把全局路径画成一条线
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      // 逐点采样
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      // 终点速度设为 0（到终点要停住）
      end_vel_.setZero();
      // 标记“已有目标”“这是一个新目标”
      have_target_ = true;
      have_new_target_ = true;
      // mode1/mode2 的目标点直接就是 world 系坐标，无需等参考 TF
      status_target_valid_ = true;
      // 最终目标基准 = 本次任务的真实最终目标。
      //   终点被占时 end_pt_ 已被 adjust 改为可达点，
      //   写成同一个点，这里不能覆盖；截断/降级的标记同样不能在这里清零
      //   （重置已在 adjustGlobalTargetIfOccupied 之前按"是否新目标"做过）。
        mission_goal_pt_ = end_pt_;
      // 新目标 → 新逻辑任务（重复收到同一目标不增加 task_id）
      if (is_new_goal)
        beginLogicalTask();
      // 新目标 → 运行状态置为 running
      armPlannerStatus();
      // 新目标是一个新的局部规划上下文。
      resetGuideAttemptForNewPlanningContext("new_target");

      /*** FSM ***/
      // 按当前状态切换：等待中/急停中 → 生成新轨迹；正在执行 → 重新规划
      // 【V5】必须包含 EMERGENCY_STOP：否则新目标无法把急停状态唤醒，
      //   （mode3 下外部只发一次路径时）任务会永久停在急停。
      // 但 TF 停机（reference_tf_stop_）必须排除：那时新目标同样无法换算，
      // 唤醒只会造成震荡，恢复交给 EMERGENCY_STOP 的 TF_RECOVERED 分支。
      if (exec_state_ == WAIT_TARGET ||
          (exec_state_ == EMERGENCY_STOP && !reference_tf_stop_))
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::TargetStart, "TRIG");
      else if (exec_state_ == EXEC_TRAJ)
        changeFSMExecState(REPLAN_TRAJ, FsmTransitionCause::TargetStart, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      // 显示全局路径
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
      visualization_->publishGlobalTrajPath(gloabl_traj);
    }
    else
    {
      // ---- 失败分支：打错误日志 ----
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory");
    }
  }

  // 根据一串航点，让规划总管生成一条全局参考轨迹。
  bool SCANReplanFSM::planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints,
                                                 GlobalPathTiming *timing)
  {
    // 参考路径至少要有两个点（第一个点当起点，最后一个点当终点）
    if (waypoints.size() < 2)
    {
      RCLCPP_WARN(node_->get_logger(), "Reference path requires at least two points");
      return false;
    }

    // 终点先记在局部变量里。只有在全局轨迹真正生成成功之后才写进 reference_end_pt_，
    // 否则规划失败时会出现"局部目标沿旧轨迹取、到达判定按新终点判"的不同源问题。
    const Eigen::Vector3d new_reference_end = waypoints.back();
    // 第一个点作为起点，其余点作为中间航点
    std::vector<Eigen::Vector3d> reference_waypoints(waypoints.begin() + 1, waypoints.end());

    // 把航点画到 RViz。稠密路径可能有几百个点，逐点发 marker 会拖慢回调；
    //   这里最多画 200 个，并保证首尾点一定显示。
    constexpr size_t kMaxGoalMarkers = 200;
    const size_t marker_stride =
        std::max<size_t>(1, (waypoints.size() + kMaxGoalMarkers - 1) / kMaxGoalMarkers);
    for (size_t i = 0; i < waypoints.size(); i += marker_stride)
    {
      visualization_->displayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3,
                                       static_cast<int>(i), reference_frame_id_);
    }
    const size_t last_waypoint = waypoints.size() - 1;
    if (last_waypoint % marker_stride != 0)
    {
      visualization_->displayGoalPoint(waypoints[last_waypoint],
                                       Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3,
                                       static_cast<int>(last_waypoint), reference_frame_id_);
    }

    // 让规划总管用这些航点生成全局参考轨迹
    bool success = planner_manager_->planGlobalTrajWaypoints(
        waypoints.front(),
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),
        reference_waypoints,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),
        timing);

    // 失败 → 打日志并返回
    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from waypoints");
      return false;
    }

    // 【原始策略】任务终点被占：沿全局轨迹回退并直接改写 end_pt_。
    reference_end_pt_ = new_reference_end;
    if (!adjustGlobalTargetIfOccupied())
      return false;
    // 采样全局轨迹（每 0.1 秒一个点）用于显示
    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    // 成功 → 此时才把终点写进 reference_end_pt_，保证它与 global_data_ 同源

    // 终点速度设为 0；标记有目标、有新目标
    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    // 显示全局路径与终点（都要指定参考坐标系，否则 RViz 里会画错位置）
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0, reference_frame_id_);
    visualization_->publishGlobalTrajPath(gloabl_traj, reference_frame_id_);
    visualization_->displayGoalPoint(reference_end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3,
                                     static_cast<int>(waypoints.size()) - 1, reference_frame_id_);

    // 成功
    return true;
  }

  // 前往“下一个”航点：把起点设成当前状态，终点设成该航点，然后规划全局轨迹。
  bool SCANReplanFSM::planNextWaypoint()
  {
    // 航点下标越界 → 报错并返回失败
    if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size())
    {
      RCLCPP_WARN(node_->get_logger(), "[navi_mode=%d] No active waypoint to plan", navi_mode_);
      return false;
    }

    // 终点 = 当前要前往的航点
    end_pt_ = active_waypoints_[current_wp_];
    // 新航点 = 新目标：旧 target_valid 与旧控制器确认先失效，成功后再置 true。
    invalidateTaskTarget();
    // 每个航点都是新的任务目标：任务级目标状态必须在这里重置，
    //   而且要在 adjustGlobalTargetIfOccupied（会调整任务终点）之前。
    if (status_is_stop_ || !status_goal_valid_ ||
        (end_pt_ - status_goal_ref_).norm() > status_goal_change_eps_)
    {
      resetMissionGoalState();
      status_goal_ref_ = end_pt_;
      status_goal_valid_ = true;
    }
    // 起点：默认用里程计；已有轨迹时用轨迹上的速度/加速度（衔接更平滑）
    setStartStateFromOdomOrCurrentTraj();

    // 规划“从起点到该航点”的全局轨迹
    //   mode2 的航点本身就在 world 系：参考系变换置单位阵，避免双重变换。
    global_frame_is_world_ = true;
    planner_manager_->setReferenceTransform(Eigen::Isometry3d::Identity());
    bool success = planner_manager_->planGlobalTraj(
        start_pt_,
        start_vel_,
        start_acc_,
        end_pt_,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    // 失败 → 报错返回
    {
      RCLCPP_ERROR(node_->get_logger(), "[navi_mode=%d] Unable to generate trajectory to waypoint %d",
                   navi_mode_, current_wp_ + 1);
      // 必须写入本次失败原因，否则上层守卫会读到上一次遗留的原因（可能被判成“非错误”而漏计）
      setStatusReason(ReplanFailure::GLOBAL_TRAJ_FAILED);
      return false;
    }

    // 检查终点是否被障碍占据
    if (!adjustGlobalTargetIfOccupied())
      return false;

    // 采样轨迹用于显示
    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    // 终点速度 0；标记有目标、有新目标
    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    // 航点坐标本身就在 world 系，目标立即可用于最终目标上下文
    status_target_valid_ = true;
    // 航点模式下每个航点本身就是"本段真实目标"。
    //   降级时 end_pt_/mission_goal_pt_ 已指向降级点，不要覆盖。
      mission_goal_pt_ = end_pt_;
    // 显示全局路径与当前航点
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->publishGlobalTrajPath(gloabl_traj);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
    // 打日志：正在前往第几个航点
    RCLCPP_INFO(node_->get_logger(), "[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f]",
                navi_mode_, current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1), end_pt_(2));

    // 新航点 = 新的局部规划上下文。
    resetGuideAttemptForNewPlanningContext("next_waypoint");
    return true;
  }

  // 判断当前是不是“按预设航点依次走”的模式（只有 navi_mode = 2 才是）。
  bool SCANReplanFSM::isWaypointSequenceMode() const
  {
    // 只有 navi_mode == 2 才是“依次走航点”模式
    return navi_mode_ == NAVI_MODE::PRESET_TARGET;
  }

  // 目标级状态复位：不再包含目标降级的落点/截断缓存。
  //   目标还没进滑动地图（occ=-1）→ 什么都不做，等走近了再判。
  //   目标在膨胀层里（occ>0）  → 四周由近到远搜一个能站的点。
  // 返回 true = 无需处理 / 已处理；false = 搜了但没找到（调用方兜底）。
  // 重置"任务级目标状态"：目标是否被截断/降级、以及实际可达点缓存。
  //   三个入口（waypointCallback / pathCallback / planNextWaypoint）在确认
  //   "这是新目标"后调用。**必须在 adjustGlobalTargetIfOccupied 之前调用**，
  //   否则会把那一轮刚算出的降级/截断结果清掉。
  void SCANReplanFSM::resetMissionGoalState()
  {
    resetControllerArrival();
  }

  // 只清"控制器到达确认"，不改动到达等待的类型和上下文。
  void SCANReplanFSM::resetControllerArrivalAck()
  {
    controller_arrival_received_ = false;
    controller_arrival_goal_id_ = 0;
    controller_arrival_traj_id_ = 0;
  }

  bool SCANReplanFSM::hasFinalArrivalWait() const
  {
    return arrival_wait_.kind == ArrivalWaitKind::FINAL_ACK;
  }

  bool SCANReplanFSM::hasCloseToGoalWait() const
  {
    return arrival_wait_.kind == ArrivalWaitKind::CLOSE_CONFIRM;
  }

  // 结束一次到达尝试：等待类型、目标/轨迹快照、控制器确认作为一个整体失效。
  //   任何状态切换/目标变化/安全事件都只走这里，避免只清了一半。
  void SCANReplanFSM::endArrivalWait(const char* reason)
  {
    if (arrival_wait_.kind == ArrivalWaitKind::NONE)
    {
      // 没有等待时也清一次确认：避免上一次尝试遗留的 ack 影响下一轮。
      resetControllerArrivalAck();
      return;
    }

    const ArrivalWaitKind old_kind = arrival_wait_.kind;
    const uint64_t old_goal_id = arrival_wait_.goal_id;
    const int64_t old_traj_id = arrival_wait_.traj_id;
    arrival_wait_ = ArrivalWait{};
    resetControllerArrivalAck();

    RCLCPP_DEBUG(node_ ? node_->get_logger() : rclcpp::get_logger("scan_replan_fsm"),
                 "[fsm] event=arrival_wait_end kind=%d goal_id=%llu traj_id=%lld reason=%s",
                 static_cast<int>(old_kind),
                 static_cast<unsigned long long>(old_goal_id),
                 static_cast<long long>(old_traj_id),
                 reason ? reason : "unknown");
  }

  // 最终轨迹已发出：绑定本次目标上下文/轨迹，等 controller 的最终确认。
  //   expected_state=EXEC_TRAJ 是最终轨迹成功后的稳定执行态；创建时可能仍在 GEN/REPLAN，
  //   调用方随后会切到 EXEC，因此不能把“刚创建的等待”当成状态不匹配立即清掉。
  void SCANReplanFSM::beginFinalArrivalWait(const char* reason)
  {
    endArrivalWait("superseded_by_final_wait");
    arrival_wait_.kind = ArrivalWaitKind::FINAL_ACK;
    arrival_wait_.goal_id = goal_context_seq_;
    arrival_wait_.traj_id = planner_manager_
        ? static_cast<int64_t>(planner_manager_->local_data_.traj_id_)
        : -1;
    arrival_wait_.goal = goal_context_goal_;
    arrival_wait_.expected_state = EXEC_TRAJ;
    RCLCPP_DEBUG(node_->get_logger(),
                 "[fsm] event=final_arrival_wait_start goal_id=%llu traj_id=%lld reason=%s",
                 static_cast<unsigned long long>(arrival_wait_.goal_id),
                 static_cast<long long>(arrival_wait_.traj_id),
                 reason ? reason : "final_plan");
  }

  // 机器人已在最终目标附近、等待 controller 最终确认。
  //   close 等待只在它进入时的执行状态内有效；任何真实状态切换都由
  //   changeFSMExecState()/有效性守卫结束它。
  void SCANReplanFSM::beginCloseToGoalWait(const char* reason)
  {
    endArrivalWait("superseded_by_close_wait");
    arrival_wait_.kind = ArrivalWaitKind::CLOSE_CONFIRM;
    arrival_wait_.goal_id = goal_context_seq_;
    arrival_wait_.traj_id = planner_manager_
        ? static_cast<int64_t>(planner_manager_->local_data_.traj_id_)
        : -1;
    arrival_wait_.goal = goal_context_goal_;
    arrival_wait_.expected_state = exec_state_;
    RCLCPP_DEBUG(node_->get_logger(),
                 "[fsm] event=close_to_goal_wait_start goal_id=%llu traj_id=%lld state=%d reason=%s",
                 static_cast<unsigned long long>(arrival_wait_.goal_id),
                 static_cast<long long>(arrival_wait_.traj_id),
                 static_cast<int>(arrival_wait_.expected_state),
                 reason ? reason : "close_to_goal");
  }

  // 当前等待是否仍属于当前目标/轨迹/状态。
  bool SCANReplanFSM::arrivalWaitContextValid() const
  {
    if (arrival_wait_.kind == ArrivalWaitKind::NONE)
      return false;
    if (!status_have_goal_ || !status_target_valid_ || !goal_context_valid_ ||
        !isFinalTaskGoalActive())
      return false;
    if (exec_state_ != arrival_wait_.expected_state)
      return false;
    if (!planner_manager_ ||
        static_cast<int64_t>(planner_manager_->local_data_.traj_id_) !=
            arrival_wait_.traj_id)
      return false;
    if (goal_context_seq_ != arrival_wait_.goal_id)
      return false;
    if ((goal_context_goal_.head<2>() - arrival_wait_.goal.head<2>()).norm() >
        status_goal_change_eps_)
      return false;
    return true;
  }

  bool SCANReplanFSM::ensureArrivalWaitContextValid(const char* where)
  {
    if (arrival_wait_.kind == ArrivalWaitKind::NONE)
      return false;
    if (arrivalWaitContextValid())
      return true;
    endArrivalWait(where ? where : "context_invalid");
    return false;
  }

  // 清确认 + 等待：目标失效、参考系跳变、暂停/新任务边界都意味着旧执行上下文结束。
  void SCANReplanFSM::resetControllerArrival()
  {
    endArrivalWait("reset_controller_arrival");
  }

  // 当前发布到控制器的"最终目标"是否就是任务最终目标：
  //   mode1/3 始终是；mode2 只有走到最后一个航点才是，中间航点仍由 FSM 推进。
  bool SCANReplanFSM::isFinalTaskGoalActive() const
  {
    if (status_fatal_ || status_is_stop_ || !status_have_goal_ || !status_target_valid_)
      return false;
    if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
      return !active_waypoints_.empty() &&
             current_wp_ + 1 >= static_cast<int>(active_waypoints_.size());
    return true;
  }

  // 根据运行模式取“目标身份”的权威定义：
  //   mode3 且仍是参考系路径时，TF 只负责把它换算到 world，不改变目标身份，
  //   所以用参考系下的有效终点；其它情况直接用 world 目标。
  Eigen::Vector3d SCANReplanFSM::finalGoalIdentityPoint() const
  {
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH && !global_frame_is_world_)
      return reference_end_pt_;
    return mission_goal_pt_;
  }

  // 把当前最终目标上下文同步给控制器。
  //   goal_id 只在目标身份（权威系目标点）或有效性变化时换代；
  //   TF 只改变世界位姿时，保持同一 goal_id、不解除已有到达确认。
  //   到达等待（final/close）期间锁定本次尝试的 goal_id/位姿，不发布漂移更新。
  void SCANReplanFSM::refreshFinalGoalContext()
  {
    if (!final_goal_pub_)
      return;

    const bool valid = isFinalTaskGoalActive();
    const Eigen::Vector3d goal = mission_goal_pt_;
    const Eigen::Vector3d identity = finalGoalIdentityPoint();

    // 目标身份变化：首次初始化、有效性切换、或权威系目标点移动超过阈值。
    //   注意 mode3 的参考 TF 漂移只改变 goal，不改变 reference_end_pt_，
    //   因此不会走这个换代分支。
    const bool valid_changed =
        !goal_context_initialized_ || valid != goal_context_valid_;
    const bool identity_changed =
        valid && goal_context_valid_ &&
        (identity.head<2>() - goal_context_identity_.head<2>()).norm() >
            status_goal_change_eps_;
    const bool context_changed = valid_changed || identity_changed;
    const bool world_pose_changed =
        valid && goal_context_valid_ &&
        (goal.head<2>() - goal_context_goal_.head<2>()).norm() >
            status_goal_change_eps_;

    if (!context_changed && !world_pose_changed)
      return;

    // 到达确认进行中（最终轨迹等待或 close-to-goal 等待）：同一逻辑目标内只允许
    //   “冻结本次尝试”的位姿，不因 TF 漂移修改 goal_id 或目标位姿。
    //   真正的身份/有效性变化仍走换代分支。
    if (arrival_wait_.kind != ArrivalWaitKind::NONE && !context_changed)
      return;

    if (context_changed)
    {
      // 真正的目标换代意味着旧到达尝试（无论 final 还是 close 等待）和它携带的
      //   确认/快照全部作废；统一生命周期清理，不区分等待类型。
      resetControllerArrival();

      ++goal_context_seq_;
      goal_context_initialized_ = true;
      if (valid)
      {
        goal_context_goal_ = goal;
        goal_context_identity_ = identity;
      }
      const bool was_valid = goal_context_valid_;
      goal_context_valid_ = valid;

      scan_planner_msgs::msg::FinalGoal msg;
      msg.goal_id = goal_context_seq_;
      msg.goal.x = goal_context_goal_.x();
      msg.goal.y = goal_context_goal_.y();
      msg.goal.z = goal_context_goal_.z();
      msg.valid = valid;
      msg.stamp = node_->now();
      final_goal_pub_->publish(msg);

      // 初始 invalid 消息不刷屏；有效性变化或真实目标换代都记录下来。
      if (valid || was_valid)
      {
        RCLCPP_INFO(node_->get_logger(),
                    "[fsm] event=final_goal_ctx goal_id=%llu valid=%d goal=(%.2f,%.2f,%.2f)",
                    static_cast<unsigned long long>(goal_context_seq_),
                    static_cast<int>(valid), goal_context_goal_.x(),
                    goal_context_goal_.y(), goal_context_goal_.z());
      }
      return;
    }

    // 同一逻辑目标内，TF 只改变世界位姿：更新发给控制器的目标坐标，
    //   但保持 goal_id 不变，也不清除可能已经收到的同代确认。
    goal_context_goal_ = goal;
    scan_planner_msgs::msg::FinalGoal msg;
    msg.goal_id = goal_context_seq_;
    msg.goal.x = goal_context_goal_.x();
    msg.goal.y = goal_context_goal_.y();
    msg.goal.z = goal_context_goal_.z();
    msg.valid = true;
    msg.stamp = node_->now();
    final_goal_pub_->publish(msg);
    RCLCPP_DEBUG(node_->get_logger(),
                 "[fsm] event=final_goal_pose goal_id=%llu goal=(%.2f,%.2f,%.2f)",
                 static_cast<unsigned long long>(goal_context_seq_),
                 goal_context_goal_.x(), goal_context_goal_.y(), goal_context_goal_.z());
  }

  // 控制器发布最终到达确认。这里只做暂存；真正的接受条件（存在有效到达等待、
  // 目标/轨迹/锁定状态匹配）在 updatePlannerStatus() 中统一校验，避免 mid-tick 竞赛。
  void SCANReplanFSM::goalArrivalCallback(
      const scan_planner_msgs::msg::GoalArrival::ConstSharedPtr &msg)
  {
    if (!msg)
      return;
    controller_arrival_received_ = true;
    controller_arrival_goal_id_ = msg->goal_id;
    controller_arrival_traj_id_ = msg->traj_id;
    RCLCPP_INFO(node_->get_logger(),
                "[fsm] event=controller_arrival goal_id=%llu traj_id=%lld",
                static_cast<unsigned long long>(msg->goal_id),
                static_cast<long long>(msg->traj_id));
  }

  void SCANReplanFSM::invalidateTaskTarget()
  {
    status_target_valid_ = false;
    resetControllerArrival();
  }

  void SCANReplanFSM::beginLogicalTask()
  {
    ++task_seq_;
  }

  // 清掉 pause/门控期间缓存的"待应用目标/路径"与 resume 用的 world 快照。
  //   任务终结时必须清：否则下一次 pause→resume 会拿上一个已结束任务的目标
  //   把机器人重新拉起来；新目标接管时也必须清（armPlannerStatus 只清 pending）。
  void SCANReplanFSM::clearResumeLatch()
  {
    have_resume_goal_ = false;
    resume_waypoints_.clear();
    pending_goal_ = false;
    pending_path_ = false;
    resume_rebuild_pending_ = false;
    resume_rebuild_fails_ = 0;
    // 任务已经结束：最后一条 /global_path 属于旧任务，不能再被
    //   motionEnabledCallback() 当成"待恢复任务"重放。
    //   这不是缓存清理，而是把"路径"与"任务"的生命周期绑定在一起。
    last_global_path_.reset();
  }

  // 任务级目标状态（截断/降级标记 + 可达点缓存 + "上一次目标"）复位。
  //   残留会让下一个任务的最终目标仍指向上一个任务的可达点（误报 goal_reached）；
  //   status_goal_valid_ 也要清，否则在同一位置再下发目标时 is_new_goal 判 false，
  //   不会走 resetMissionGoalState，残留标记会一直带下去。
  void SCANReplanFSM::clearMissionGoalState()
  {
    resetMissionGoalState();
    status_goal_valid_ = false;
  }

  bool SCANReplanFSM::adjustGlobalTargetIfOccupied()
  {
    auto map = planner_manager_->grid_map_;
    auto &global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;
    if (!map || duration < 1e-3)
      return true;

    // mode3 的 global_data_ 在参考系，必须先换算到 world 再查地图。
    // TF 暂时不可用时不在这里判障，交给 getLocalTarget() 的 TF 保护；
    // 下次 REPLAN 再判断，避免把暂时没 TF 误判成目标不可达。
    bool tf_ok = true;
    Eigen::Isometry3d reference_to_world = Eigen::Isometry3d::Identity();
    if (!global_frame_is_world_)
      reference_to_world = effectiveReferenceTransform(tf_ok);
    if (!tf_ok)
      return true;
    auto toWorld = [&](const Eigen::Vector3d &pt) {
      return scan_planner::referencePointToWorld(
          reference_to_world, pt, global_frame_is_world_);
    };

    constexpr double sample_dt = 0.05;
    const int sample_num = std::max(1, static_cast<int>(std::ceil(duration / sample_dt)));
    const Eigen::Vector3d final_pt_ref = global_data.global_traj_.evaluate(duration);
    const Eigen::Vector3d final_prev_ref =
        global_data.global_traj_.evaluate(duration * (sample_num - 1) / sample_num);
    const Eigen::Vector3d final_pt = toWorld(final_pt_ref);
    const Eigen::Vector3d final_prev = toWorld(final_prev_ref);

    // 原始策略：终点不在滑动地图内(-1)或本身空闲(0)都不处理。
    if (map->getInflateOccupancy(final_pt, estimateYawFromSegment(final_prev, final_pt)) <= 0)
      return true;

    // 原始策略：沿全局轨迹从末端向前回退，找最后一个自由点，直接改 end_pt_。
    for (int i = sample_num; i >= 0; --i)
    {
      const double t = duration * i / sample_num;
      const double prev_t = duration * std::max(0, i - 1) / sample_num;
      const Eigen::Vector3d pt_ref = global_data.global_traj_.evaluate(t);
      const Eigen::Vector3d prev_ref = global_data.global_traj_.evaluate(prev_t);
      const Eigen::Vector3d pt = toWorld(pt_ref);
      const Eigen::Vector3d prev_pt = toWorld(prev_ref);
      if (map->getInflateOccupancy(pt, estimateYawFromSegment(prev_pt, pt)) != 0)
        continue;

      end_pt_ = pt;
      // 当前最终目标上下文读 mission_goal_pt_，必须与新 end_pt_ 同步；
      // status_goal_ref_ 仍保留"下发的原始目标"，用于重复路径/新目标判定。
      mission_goal_pt_ = pt;
      // mode3 由 monitorReferenceTransform 每拍从 reference_end_pt_ 重算 end_pt_，
      //   不回写参考系终点就会被下一拍覆盖回被占原点。
      reference_end_pt_ = pt_ref;
      global_data.global_duration_ = t;
      global_data.last_progress_time_ = std::min(global_data.last_progress_time_, t);
      // 目标点被截断/调整 → 旧到达尝试及控制器确认全部失效；
      //   下一拍会递增 goal_id 发布新上下文。
      endArrivalWait("goal_endpoint_adjusted");
      RCLCPP_INFO(node_->get_logger(),
                  "[fsm] event=goal_endpoint_adjusted rid=%llu from=(%.2f,%.2f,%.2f) "
                  "to=(%.2f,%.2f,%.2f) t=%.2f",
                  static_cast<unsigned long long>(replan_rid_),
                  final_pt(0), final_pt(1), final_pt(2),
                  pt(0), pt(1), pt(2), t);
      return true;
    }

    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                          "[fsm] event=goal_unreachable rid=%llu reason=no_free_point",
                          static_cast<unsigned long long>(replan_rid_));
    return false;
  }

  // 回调：收到外部给的一条全局路径时触发（navi_mode = 3）。
  // 会把路径上每个点抬高 body_height_，再转成全局轨迹。
  void SCANReplanFSM::pathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg, bool is_resume)
  {
    // 可选的全局路径构建计时：A=本回调入口，B/C=manager 里 solver 前后，
    // D=本回调返回前。仅当开关打开且实际调用 solver 时打印一条汇总日志。
    const bool path_timing_enabled = global_path_timing_enable_;
    GlobalPathTiming path_timing;
    if (path_timing_enabled)
      path_timing.path_begin = std::chrono::steady_clock::now();

    // 进程内终态：只接受重启，不再受理新路径。
    if (status_fatal_)
      return;
    // 空路径 → 忽略
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Received empty initial_path; ignoring");
      return;
    }

    if (path_timing_enabled)
      path_timing.input_points = msg->poses.size();

    // 收到参考路径先做三项校验：必须有里程计、必须带坐标系、各点坐标系要一致
    if (!have_odom_)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "No odometry yet; ignoring initial_path");
      return;
    }

    if (msg->header.frame_id.empty())
    {
      RCLCPP_WARN(node_->get_logger(), "Ignoring initial_path with an empty frame_id");
      return;
    }
    for (const auto &pose : msg->poses)
    {
      if (!pose.header.frame_id.empty() && pose.header.frame_id != msg->header.frame_id)
      {
        RCLCPP_WARN(node_->get_logger(), "Ignoring initial_path with mixed pose frames");
        return;
      }
    }

    // 把路径上每个点转成三维航点
    std::vector<Eigen::Vector3d> waypoints;
    // 把路径上的点统一换算成 world 系下的三维航点（内部会补上 body_height_，因为外部给的是地面高度）
    std::string path_error;
    if (!prepareReferenceWaypoints(*msg, body_height_, 0.5, waypoints, &path_error))
    {
      RCLCPP_WARN(node_->get_logger(), "Ignoring initial_path: %s", path_error.c_str());
      return;
    }
    if (path_timing_enabled)
      path_timing.prepared_points = waypoints.size();

    // 缓存最近一条可用的全局路径：外部 resume 时用它重建
    last_global_path_ = msg;
    // 外部停止期间只缓存、不规划（恢复时再重建）。
    //   同时置 pending_path_：恢复时若参考 TF 还不回来（mode3），本次路径没法换算，
    //   只有等 TF 恢复后再补应用一次——全局规划器通常只发一次，错过就永久丢失。
    if (externally_stopped_)
    {
      pending_path_ = true;
      RCLCPP_INFO(node_->get_logger(), "External STOP active: /global_path cached, not planning");
      return;
    }
    // 外部未使能期间同理：解冻时由 motionEnabledCallback 应用（它不会因为旧任务还在而丢掉）
    if (!motion_enabled_)
    {
      pending_path_ = true;
      RCLCPP_INFO(node_->get_logger(), "motion disabled: /global_path cached, not planning");
      return;
    }
    // 走到这里说明这条路径马上要被正式消费，之前挂起的 pending 到此结束
    pending_path_ = false;
    // 运行状态：目标变了、重复路径、或"已到达(idle)"后又来路径 → 都算新目标事件。
    //   goal_changed 单独记：它是"任务级目标状态（截断/降级标记）要不要重置"的唯一依据。
    const bool goal_moved =
        status_goal_valid_ &&
        (waypoints.back() - status_goal_ref_).norm() > status_goal_change_eps_;
    const bool goal_changed = !status_goal_valid_ || goal_moved;
    const bool status_new_goal = status_is_stop_ || goal_changed;
    if (status_new_goal)
    {
      status_goal_ref_ = waypoints.back();
      status_goal_valid_ = true;
      // 新路径意味着新的逻辑任务：即使本次重建暂时失败、后续重试成功，
      //   task_id 也只在这里递增一次（重试时 status_new_goal 已为 false）。
      beginLogicalTask();
      // 旧 target_valid 与旧控制器确认必须先失效。
      //   重复收到同一条路径不走这里，避免周期性重发反复清理等待状态。
      invalidateTaskTarget();
    }

    // 记住这条参考路径的坐标系，并清掉上一轮的 TF 状态
    reference_frame_id_ = msg->header.frame_id;
    have_last_reference_transform_ = false;
    // 【必须在生成轨迹之前重置】本函数一旦被调用，就说明 global_data_ 将按
    //   "参考系下的路径"重建（而不是 resume 第 2 级用 world 快照拟合的轨迹）。
    //   若放在 success 分支里，规划失败时它会残留为 true，
    //   于是 getLocalTarget 会拿参考系下的轨迹却跳过 TF 变换 → 目标点全错。
    global_frame_is_world_ = false;
    // 收到参考路径即视为触发
    trigger_ = true;
    // 用这些航点生成全局轨迹
    bool success = planGlobalTrajByWaypoints(
        waypoints, path_timing_enabled ? &path_timing : nullptr);
    if (success)
      planner_manager_->setGlobalReferenceFromExternal(true);

    // 成功 → 按当前状态切到“生成新轨迹”或“重新规划”
    if (success)
    {
      // 新全局路径必须强制替换旧目标/旧失败状态。
      have_target_ = true;
      have_new_target_ = true;
      status_is_stop_ = false;
      // 只有“真正的新目标”才清掉控制器确认与等待状态；重复收到同一条路径
      // （外部全局规划器可能周期性重发）不应该反复重置任务级状态。
      if (status_new_goal)
      {
        resetControllerArrival();
      }

      // 【V3】最终目标基准 = 任务的真实最终目标（参考系下记录，换到 world 后再用）。
      //   end_pt_ 之后会被 adjustGlobalTargetIfOccupied / 局部目标逻辑改写。
      //
      // 【目标幂等】只有目标真的换了才重置任务级目标状态。
      //   外部全局规划器会周期性重发同一条路径（见本函数上方注释），
      //   若无条件清零会反复重置任务级状态（旧逻辑下曾出现重复降级）。
      //   现在目标被占由 adjust 沿轨迹回退，不再做目标附近搜索。
      //
      //   这里**不能**用 is_resume 一刀切：resume 第 1 级重放的 last_global_path_
      //   可能正是"暂停期间换过的新目标"，此时旧任务的 truncated/degraded 标记会
      //   带进新任务，而最终目标仍会读旧目标。
      //   → 机器人还在旧截断点附近时会对新目标误报 goal_reached。
      //   "目标是否变了"比"是不是 resume"更本质，因此只认 goal_changed。
      if (goal_changed)
        resetMissionGoalState();

      // 目标点必须立刻换算到 world 系，否则 updatePlannerStatus 会拿陈旧/未初始化的
      // end_pt_ 做距离判定，机器人在旧目标附近且静止时会被误判为“已到达”。
      // 拿不到参考 TF 时先标记无效，等 monitorReferenceTransform 成功后再置位。
      Eigen::Isometry3d reference_to_world;
      const bool have_ref = lookupReferenceTransform(reference_to_world);
      if (have_ref)
      {
        end_pt_ = reference_to_world * reference_end_pt_;
        // 任务的真实最终目标（world 系），最终目标上下文只看它
        mission_goal_pt_ = end_pt_;
        status_target_valid_ = true;
      }
      else
      {
        status_target_valid_ = false;
      }

      // 【world 系路径快照】供 resume 时参考 TF 已不可用的兜底。
      //   这里保存**完整**路径的 world 坐标；若之后发生截断，
      //   目标回退后的实际终点以 mission_goal_pt_ 为准。
      //   （global_frame_is_world_ 已在本函数开头置 false，此处不再重复。）
      if (have_ref)
      {
        resume_waypoints_.clear();
        resume_waypoints_.reserve(waypoints.size());
        for (const auto &wp : waypoints)
          resume_waypoints_.push_back(reference_to_world * wp);
      }
      else
      {
        // 拿不到参考 TF 时，旧快照的世界坐标已不可信（路径可能换了，
        //   或参考系已漂移）。必须清空，宁可让 resume 退回第 3 级，也不能用错坐标。
        resume_waypoints_.clear();
      }

      // 目标变化 → 进入 running（task_id 已在上面的 status_new_goal 分支递增）
      if (status_new_goal)
        armPlannerStatus();
      // 外部 /global_path 只发一次；每次成功接受都是一条新的参考路径上下文。
      resetGuideAttemptForNewPlanningContext("new_reference_path");

      /*** FSM ***/
      // 【V5】新路径同样能唤醒 EMERGENCY_STOP，但**排除 TF 停机的急停**：
      //   此时参考 TF 还不可用，新路径也无法换算到 world 系，
      //   若在这里唤醒就会变成"路径重发 → 唤醒 → 又 TF 超时 → 再急停"的高频震荡，
      //   而且机器人根本没停住。TF 恢复由 EMERGENCY_STOP 内的 TF_RECOVERED 分支负责。
      if (exec_state_ == WAIT_TARGET ||
          (exec_state_ == EMERGENCY_STOP && !reference_tf_stop_))
      {
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::TargetStart, "TRIG");
      }
      else if (exec_state_ == EXEC_TRAJ)
      {
        changeFSMExecState(REPLAN_TRAJ, FsmTransitionCause::TargetStart, "TRIG");
      }
      else if (exec_state_ == REPLAN_TRAJ || exec_state_ == GEN_NEW_TRAJ)
      {
        // 新路径到达时，REPLAN_TRAJ/GEN_NEW_TRAJ 里的旧失败循环必须退出
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::TargetStart, "NEW_PATH");
      }

      // 打日志确认已接受参考路径
      // resume 只影响日志与"是否同一任务"的语义；任务级目标状态由 goal_changed 决定
      RCLCPP_INFO(node_->get_logger(), "Reference path accepted (resume=%d new_goal=%d)",
                  static_cast<int>(is_resume), static_cast<int>(status_new_goal));
    }
    // 失败 → 报错
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from reference path");
    }

    // 可选全局路径计时汇总（只观测）：
    //   solver_* 是 manager 中 minSnap/buildSpline 调用前后；
    //   total_ms 覆盖整个 pathCallback；other_ms = total - solver。
    // 只在真正进入 solver 的路径回调上打印；早退/门控缓存/路径缓存不打印。
    if (path_timing_enabled && path_timing.solver_called)
    {
      const auto path_end = std::chrono::steady_clock::now();
      using Ms = std::chrono::duration<double, std::milli>;
      const double solver_begin_ms =
          Ms(path_timing.solver_begin - path_timing.path_begin).count();
      const double solver_end_ms =
          Ms(path_timing.solver_end - path_timing.path_begin).count();
      const double solver_ms =
          Ms(path_timing.solver_end - path_timing.solver_begin).count();
      const double total_ms = Ms(path_end - path_timing.path_begin).count();
      const double other_ms = total_ms - solver_ms;
      RCLCPP_INFO(node_->get_logger(),
                  "[GlobalTraj] event=path_timing type=%s solver=%s ok=%d resume=%d "
                  "max_points=%d input_points=%zu prepared_points=%zu "
                  "solver_points=%zu segments=%zu solver_begin_ms=%.3f "
                  "solver_end_ms=%.3f solver_ms=%.3f total_ms=%.3f other_ms=%.3f",
                  path_timing.global_type.c_str(), path_timing.solver.c_str(),
                  static_cast<int>(success), static_cast<int>(is_resume),
                  planner_manager_->pp_.global_path_max_points_,
                  path_timing.input_points, path_timing.prepared_points,
                  path_timing.solver_points, path_timing.solver_segments,
                  solver_begin_ms, solver_end_ms, solver_ms, total_ms, other_ms);
    }
  }

  // 回调：每收到一帧里程计就执行。
  // 作用：更新“我现在在哪、速度多少”，记录首帧高度，并画出机器人外形。
  // 这是整个程序的数据来源——没有里程计就寸步难行。
  void SCANReplanFSM::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
  {
    // 更新当前位置 (x, y, z)
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    // 模式 1：用首帧里程计的高度作为 RViz 目标点的默认高度（只做一次）
    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET && !rviz_height_ready_)
    {
      rviz_goal_height_ = odom_pos_(2);
      rviz_height_ready_ = true;
      RCLCPP_INFO(node_->get_logger(), "Set RViz goal height from initial body_pose z: %.3f", rviz_goal_height_);
    }

    // odom twist 按 nav_msgs/Odometry 约定位于 child_frame_id（真机 /lio/robo/odom 为 base）。
    // 规划器使用 world 系速度：先更新同一帧姿态，再把 twist 从机体系旋转到世界系。
    const Eigen::Quaterniond odom_quat(
        msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    if (odom_quat.norm() > 1e-9)
      odom_orient_ = odom_quat.normalized();
    else
      odom_orient_.setIdentity();

    const Eigen::Vector3d linear_body(msg->twist.twist.linear.x,
                                      msg->twist.twist.linear.y,
                                      msg->twist.twist.linear.z);
    odom_vel_ = odom_orient_ * linear_body;

    // 由世界系 odom 线速度差分估计加速度，并做一阶低通，供 mode3 规划起点使用。
    //   时间间隔异常（重复时间戳、回调停顿、时钟跳变）时清零，避免尖峰。
    const rclcpp::Time odom_now = node_->now();
    if (have_last_odom_for_acc_)
    {
      const double dt = (odom_now - last_odom_acc_time_).seconds();
      if (dt > 1e-3 && dt < 0.2)
      {
        const Eigen::Vector3d raw_acc =
            (odom_vel_ - last_odom_vel_for_acc_) / dt;
        constexpr double kAccFilterTau = 0.10;  // 一阶低通时间常数(s)
        const double alpha = 1.0 - std::exp(-dt / kAccFilterTau);
        odom_acc_ = (1.0 - alpha) * odom_acc_ + alpha * raw_acc;
      }
      else
      {
        odom_acc_.setZero();
      }
    }
    else
    {
      odom_acc_.setZero();
    }
    last_odom_vel_for_acc_ = odom_vel_;
    last_odom_acc_time_ = odom_now;
    have_last_odom_for_acc_ = true;

    // 标记“已收到里程计”——这是状态机从 INIT 走出来的前提条件
    have_odom_ = true;
    // 预设航点模式：第一帧里程计到达后启动航点导航（只做一次）
    if (navi_mode_ == NAVI_MODE::PRESET_TARGET && !preset_started_)
    {
      preset_started_ = true;
      planGlobalTrajbyGivenWps();
    }
  }

  // 回调：底盘告诉规划器“我正在原地转向，先别推进轨迹”（消息是 true/false）。
  void SCANReplanFSM::executionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg)
  {
    // 记录底盘是否“冻结”（正在原地转向）
    execution_frozen_ = msg->data;
  }

  // 启动自检：冻结信号的发布者数量。
  //   规划器是订阅端，控制器是唯一发布端。若控制器跑的是旧版本（发布旧话题名）
  //   或压根没起，这里会一直是 0 —— 两端都不会报错，行为却退化成"原地转向时
  //   轨迹时钟照走"。每 5 s 查一次，连续 3 次为 0 才告警，避免启动时序误报。
  void SCANReplanFSM::checkExecutionFrozenLink()
  {
    const size_t publishers =
        execution_frozen_sub_ ? execution_frozen_sub_->get_publisher_count() : 0;
    ++link_check_attempts_;
    if (publishers > 0)
    {
      RCLCPP_INFO(node_->get_logger(),
                  "[fsm] event=link_check topic=planning/execution_frozen publishers=%zu",
                  publishers);
      if (startup_link_timer_)
        startup_link_timer_->cancel();
      return;
    }
    if (link_check_attempts_ >= 3)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "[fsm] event=link_check topic=planning/execution_frozen publishers=0 "
                  "action=warn hint=\"controller not running, or planner/controller build "
                  "mismatch (both nodes must come from the same build)\"");
      if (startup_link_timer_)
        startup_link_timer_->cancel();
    }
  }

  // 处理上面的“冻结”信号：
  // 如果底盘正在原地转向，就把局部轨迹的开始时间往后推，等于让轨迹时钟暂停，
  // 这样轨迹不会在机器人还没转过来时就白白走完。
  // 把机器人实测位置投影到当前局部轨迹上，返回它对应的轨迹时刻。
  //   窗口 [-3.0, +1.0] 秒：偏向负方向是因为机器人通常落后；窗口化避免轨迹自交跳支；
  //   只比较 xy（轨迹与 odom 的 z 有约 0.14 m 偏置）。
  //   时间冻结与兜底判定共用。
  double SCANReplanFSM::projectOdomToTrajParam(double t_hint) const
  {
    const LocalTrajData *info = &planner_manager_->local_data_;
    if (info->duration_ <= 1e-5)
      return std::max(0.0, t_hint);

    const double t_max = info->duration_;
    double best_t = std::min(std::max(t_hint, 0.0), t_max);
    // 窗口 [-1.0, +1.0] 秒：与控制器 projectOntoTrajClamped 保持一致。
    //   两边窗口不同会让"规划器判定的进度"与"控制器判定的进度"差出几秒，
    //   冻结/超前夹紧互相抵消（V23）。
    const double lo = std::max(0.0, t_hint - 1.0);
    const double hi = std::min(t_max, t_hint + 1.0);
    constexpr double step = 0.02;
    double best_d = std::numeric_limits<double>::max();
    for (double t = lo; t <= hi + 1e-9; t += step)
    {
      const Eigen::Vector3d p = info->position_traj_.evaluateDeBoorT(t);
      const double d = (p.head<2>() - odom_pos_.head<2>()).squaredNorm();
      if (d < best_d)
      {
        best_d = d;
        best_t = t;
      }
    }
    return best_t;
  }

  // 为 FSM 侧兜底预计算当前局部轨迹的 XY 弧长和各时刻之后的最大速度。
  //   轨迹每次更新 traj_id 都会递增，因此只需按 traj_id 缓存一次。
  void SCANReplanFSM::rebuildFallbackArcData()
  {
    fallback_arc_t_.clear();
    fallback_arc_s_.clear();
    fallback_arc_vmax_suffix_.clear();
    fallback_arc_total_length_ = 0.0;

    const LocalTrajData &info = planner_manager_->local_data_;
    fallback_arc_traj_id_ = info.traj_id_;
    if (!(info.duration_ > 1e-6))
      return;

    constexpr double kSampleDt = 0.02;
    std::vector<double> times;
    for (double t = 0.0; t < info.duration_ - 1e-9; t += kSampleDt)
      times.push_back(t);
    times.push_back(info.duration_);
    if (times.size() < 2)
      return;

    std::vector<double> speeds;
    speeds.reserve(times.size());
    Eigen::Vector3d prev = info.position_traj_.evaluateDeBoorT(times.front()).head<3>();
    double arc = 0.0;
    for (size_t i = 0; i < times.size(); ++i)
    {
      const double t = times[i];
      const Eigen::Vector3d pos = info.position_traj_.evaluateDeBoorT(t).head<3>();
      if (i > 0)
        arc += (pos - prev).head<2>().norm();
      const double speed = info.velocity_traj_.evaluateDeBoorT(t).head<2>().norm();
      fallback_arc_t_.push_back(t);
      fallback_arc_s_.push_back(arc);
      speeds.push_back(std::isfinite(speed) ? speed : 0.0);
      prev = pos;
    }
    fallback_arc_total_length_ = arc;

    fallback_arc_vmax_suffix_.assign(times.size(), 0.0);
    double running_max = 0.0;
    for (size_t i = times.size(); i-- > 0;)
    {
      running_max = std::max(running_max, speeds[i]);
      fallback_arc_vmax_suffix_[i] = running_max;
    }
  }

  double SCANReplanFSM::fallbackRemainingLength(double t) const
  {
    if (fallback_arc_t_.empty())
      return 0.0;
    const double duration = fallback_arc_t_.back();
    const double tc = std::clamp(t, 0.0, duration);
    size_t idx = 0;
    while (idx + 1 < fallback_arc_t_.size() && fallback_arc_t_[idx + 1] <= tc)
      ++idx;
    double s = fallback_arc_s_[idx];
    if (idx + 1 < fallback_arc_t_.size() && fallback_arc_t_[idx + 1] > fallback_arc_t_[idx])
    {
      const double alpha = std::clamp(
          (tc - fallback_arc_t_[idx]) /
              (fallback_arc_t_[idx + 1] - fallback_arc_t_[idx]),
          0.0, 1.0);
      s += alpha * (fallback_arc_s_[idx + 1] - fallback_arc_s_[idx]);
    }
    return std::max(0.0, fallback_arc_total_length_ - s);
  }

  double SCANReplanFSM::fallbackRemainingMaxSpeed(double t) const
  {
    if (fallback_arc_vmax_suffix_.empty())
      return 0.0;
    const double duration = fallback_arc_t_.back();
    const double tc = std::clamp(t, 0.0, duration);
    size_t idx = 0;
    while (idx + 1 < fallback_arc_t_.size() && fallback_arc_t_[idx + 1] <= tc)
      ++idx;
    return fallback_arc_vmax_suffix_[idx];
  }

  // 当前系统是否已经进入“最终接近”阶段：与控制器 final_approach 的距离判据保持一致。
  //   最终段标记由发布轨迹时单独检查；这里按最终目标和当前轨迹末端到最终目标的距离做豁免。
  bool SCANReplanFSM::fallbackFinalApproachActive() const
  {
    if (!isFinalTaskGoalActive() || !goal_context_valid_ || !have_odom_)
      return false;
    const LocalTrajData &info = planner_manager_->local_data_;
    if (!(info.duration_ > 1e-5))
      return false;
    const Eigen::Vector3d goal = goal_context_goal_;
    const double goal_distance = (goal - odom_pos_).head<2>().norm();
    const Eigen::Vector3d traj_end = info.position_traj_.evaluateDeBoorT(info.duration_);
    const double traj_end_to_goal = (traj_end - goal).head<2>().norm();
    return goal_distance <= fallback_stop_final_approach_radius_ ||
           traj_end_to_goal <= fallback_stop_finish_dist_;
  }

  // FSM 侧的后继缺失兜底判定：剩余弧长已经不足以在当前速度下安全停车时，
  // 由 FSM 自己进入 EMERGENCY_STOP，后续复用原有急停→停稳→重规划流程。
  bool SCANReplanFSM::maybeTriggerFallbackStop()
  {
    if (fallback_stop_recovery_ || !have_odom_ || !have_target_)
      return false;
    if (execution_frozen_ || resume_rebuild_pending_)
      return false;
    if (exec_state_ == EMERGENCY_STOP)
      return false;
    if (current_traj_is_final_segment_ || arrival_wait_.kind != ArrivalWaitKind::NONE)
      return false;
    if (fallbackFinalApproachActive())
      return false;

    const LocalTrajData &info = planner_manager_->local_data_;
    if (!(info.duration_ > 1e-5) || info.start_time_.seconds() <= 1e-5)
      return false;
    if (fallback_arc_traj_id_ != info.traj_id_ || fallback_arc_t_.empty())
      rebuildFallbackArcData();
    if (fallback_arc_total_length_ <= 1e-6)
      return false;

    const double t_wall = (node_->now() - info.start_time_).seconds();
    const double t_cur = std::clamp(t_wall, 0.0, info.duration_);
    const double t_proj = projectOdomToTrajParam(t_cur);
    const double remaining_length = fallbackRemainingLength(t_proj);
    const double remaining_vmax = fallbackRemainingMaxSpeed(t_proj);
    const double odom_speed = odom_vel_.head<2>().norm();
    const double speed_used = std::max(odom_speed, remaining_vmax);
    const double required_stop_distance =
        speed_used * fallback_stop_latency_ +
        (speed_used * speed_used) / (2.0 * fallback_stop_decel_) +
        fallback_stop_margin_;
    if (remaining_length > required_stop_distance)
      return false;

    RCLCPP_WARN(node_->get_logger(),
                "[fsm] event=fallback_stop traj_id=%d t=%.2f remaining=%.3fm "
                "stop_dist=%.3fm v_used=%.3f",
                info.traj_id_, t_proj, remaining_length, required_stop_distance, speed_used);
    setStatusReason(ReplanFailure::FALLBACK_STOP);
    fallback_stop_recovery_ = true;
    need_hover_stop_ = false;
    endArrivalWait("fallback_stop");
    callEmergencyStop(odom_pos_);
    flag_escape_emergency_ = false;
    changeFSMExecState(EMERGENCY_STOP, FsmTransitionCause::SafetyEnter, "FALLBACK_STOP");
    return true;
  }

  void SCANReplanFSM::updateLocalTrajTimeFreeze()
  {
    // 距上次处理过了多少秒
    const rclcpp::Time now = node_->now();
    double dt = (now - last_freeze_update_time_).seconds();
    // 更新“上次处理时间”
    last_freeze_update_time_ = now;

    // 时间差异常（<=0 或 >0.2 秒）→ 忽略本次，防止时钟跳变
    if (dt <= 0.0 || dt > 0.2)
      return;

    // 取出当前局部轨迹数据
    LocalTrajData *info = &planner_manager_->local_data_;
    // 轨迹还没开始 / 时长为 0 → 无事可做
    if (info->start_time_.seconds() < 1e-5 || info->duration_ <= 1e-5)
      return;

    // 【P4】轨迹时钟跟随实际进度：连续夹住，不允许 t_wall 比“实测投影进度”超前超过 max_lead。
    //   为什么改 start_time_ 而不是各个 t_cur 调用点：t_cur 有 5 个消费者
    //   （planFromCurrentTraj / setStartStateFromOdomOrCurrentTraj / checkCollisionCallback /
    //    EXEC_TRAJ 的重规划冷却 / reboundReplan 的 Case B），改时钟本身一处生效。
    const double t_wall = (now - info->start_time_).seconds();
    double t_proj = t_wall;
    if (have_odom_ && t_wall > 0.0)
      t_proj = projectOdomToTrajParam(t_wall);

    if (traj_clock_max_lead_ > 0.0 && have_odom_ && t_wall > 0.0)
    {
      const double lead = t_wall - t_proj;
      if (lead > traj_clock_max_lead_)
        info->start_time_ += rclcpp::Duration::from_seconds(lead - traj_clock_max_lead_);
    }

    // 1 Hz 诊断：t_cur 与"实际投影进度 + 允许超前量"的关系
    {
      const double t_cur_now = (now - info->start_time_).seconds();
      RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "[traj-clock] t_wall=%.2f t_proj=%.2f t_cur=%.2f lead=%.2f max_lead=%.2f dur=%.2f traj_id=%d",
                           t_wall, t_proj, t_cur_now, t_cur_now - t_proj, traj_clock_max_lead_,
                           info->duration_, info->traj_id_);
    }

    // 原有逻辑：底盘原地转向 / 外部未使能期间 → 冻结轨迹时钟
    if (execution_frozen_ || !motion_enabled_)
      info->start_time_ += rclcpp::Duration::from_seconds(dt);
  }

  // 收到新目标时进入 running；若之前是 goal_reached，这里把它重置。
  void SCANReplanFSM::armPlannerStatus()
  {
    // 终态 error 下不再启动新任务（正常调用链已经在入口拦截，这里是最后一道防线）。
    if (status_fatal_)
      return;
    // 【V5】新目标意味着"上一轮失败太多"的语义已失效：
    //   若不清掉，EMERGENCY_STOP 的 need_hover_stop_ 分支会立刻把新目标丢掉。
    need_hover_stop_ = false;
    // 新目标是新局面：清掉"任务失败终结"的单发标记与计数
    status_task_failed_ = false;
    status_task_canceled_ = false;
    resetControllerArrival();
    status_have_goal_ = true;
    status_is_stop_ = false;
    status_problem_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
    status_reason_ = ReplanFailure::NONE;
    if (!status_fatal_)
      status_reasons_.clear();  // 终态 error 后保留原因，供上报
    // 任务已正式接管：门控期间缓存的"待应用目标/路径"到此消费完毕
    pending_goal_ = false;
    pending_path_ = false;
    resume_rebuild_pending_ = false;
    resume_rebuild_fails_ = 0;
    // 外部停止期间不发 running（状态话题保持 stopped）
    if (!externally_stopped_)
      publishPlannerStatus("running");
  }

  // 统计"执行进展"：只用物理量（到目标的实际距离 + 实际速度），不看时间。
  // 用"距离包络"：只有比历史最近还近 eps 才算有进展，绕路/回摆不算。
  // 外部使能回调：
  //   false：主循环门控冻结规划，同时复用急停前半段下发静止 B 样条。控制器不再
  //          订阅 /motion_enabled，必须由这条静止轨迹让 controller 停下；任务状态
  //          和上下文保留，不把运动失能等同于 /mission/control=pause。
  //   true：优先处理冻结期间缓存的新路径/新目标。没有新目标时，原任务的局部轨迹
  //         已被静止轨迹替换，必须切 GEN 从当前 odom 重新规划，不能解冻继续执行。
  //   解冻要区分两件事，顺序不能反：
  //     ① 冻结期间收到了新路径/新目标 → 那是**新任务**，必须优先应用。原来用
  //        `!have_target_` 当判据：冻结时旧任务的 have_target_ 仍为 true，新目标
  //        会被静默丢掉（mode1 的 RViz 目标只发一次，丢了就再也不会来）；
  //     ② 什么都没收到 → 回到"继续旧任务"，从当前 odom 重新生成轨迹。
  //   运动使能仍与任务暂停相互独立；true 不会清除 externally_stopped_。
  void SCANReplanFSM::motionEnabledCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg)
  {
    // 进入进程内终态后，外部使能不再改变 FSM/任务状态。
    if (status_fatal_)
      return;
    if (!msg)
      return;
    if (msg->data == motion_enabled_)
    {
      if (msg->data)
      {
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "motion_enabled=true ignored: already enabled; publish a new target/path to change task");
      }
      return;
    }
    motion_enabled_ = msg->data;
    if (!motion_enabled_)
    {
      // 冻结：新目标/新路径由各自回调缓存并置 pending。
      //   控制器不再订阅 /motion_enabled，这里必须下发静止轨迹；不改变任务状态，
      //   也不清任务上下文，后续 true 会重新规划。
      flag_escape_emergency_ = true;
      if (have_odom_)
        emitEmergencyStopIfPending();
      else
        flag_escape_emergency_ = false;
      resetControllerArrival();
      RCLCPP_WARN(node_->get_logger(),
                  "motion_enabled=false: stop trajectory published, planning gated");
      return;
    }
    RCLCPP_INFO(node_->get_logger(), "motion_enabled=true: resume planning / cmd_vel");

    // ① 冻结期间收到的新路径（mode3）：按新任务处理
    if (pending_path_ && last_global_path_ && !last_global_path_->poses.empty())
    {
      RCLCPP_INFO(node_->get_logger(),
                  "motion enabled: applying /global_path received while frozen");
      pathCallback(last_global_path_, /*is_resume=*/false);
      if (have_target_ && hasUsableGlobalTraj() && status_target_valid_)
      {
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::TargetStart, "MOTION_ENABLE");
      }
      else
      {
        // 这条路径暂时建不出可用轨迹：重新使能后任务仍然成立，
        //   回 running 交给"重建重试"（与 resume 共用预算），不要静默丢弃。
        RCLCPP_WARN(node_->get_logger(),
                    "motion enabled: that /global_path produced no usable global traj yet; "
                    "retrying rebuild while running");
        changeFSMExecState(WAIT_TARGET, FsmTransitionCause::WaitRebuild, "MOTION_ENABLE_PENDING");
        armPlannerStatus();
        resume_rebuild_pending_ = true;
        setStatusReason(ReplanFailure::GLOBAL_TRAJ_FAILED);
      }
      return;
    }

    // ① 冻结期间收到的新目标（mode1/2）
    if (pending_goal_ && have_resume_goal_)
    {
      RCLCPP_INFO(node_->get_logger(),
                  "motion enabled: applying goal received while frozen (%.2f,%.2f,%.2f)",
                  resume_goal_pt_(0), resume_goal_pt_(1), resume_goal_pt_(2));
      // 冻结期间缓存的新目标 = 新逻辑任务（即使首次重建失败、后续重试成功也不重复计数）
      beginLogicalTask();
      if (planGlobalFromWorldGoal(resume_goal_pt_))
      {
        resetGuideAttemptForNewPlanningContext("motion_goal");
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::TargetStart, "MOTION_ENABLE");
        armPlannerStatus();
      }
      else
      {
        // 目标暂时建不出来（例如目标点附近没有可站的位置）：任务仍然成立，
        //   回 running 交给重建重试；原来只打一条 WARN 就 return，
        //   pending_goal_ 再也不会被检查（只有 motion_enabled_ 跳变时才看它）——
        //   重新使能后点了目标，结果目标被永久挂起、状态还是 idle。
        RCLCPP_WARN(node_->get_logger(),
                    "motion enabled: cached goal produced no usable global traj yet; "
                    "retrying rebuild while running");
        changeFSMExecState(WAIT_TARGET, FsmTransitionCause::WaitRebuild, "MOTION_ENABLE_PENDING");
        armPlannerStatus();
        resume_rebuild_pending_ = true;
        setStatusReason(ReplanFailure::GLOBAL_TRAJ_FAILED);
      }
      return;
    }

    // ② 没有新目标：只有"已经没目标"时才需要从缓存重建；已有目标的情况在 ③ 重新规划。
    //   这里要求 status_have_goal_：任务已经结束（idle）时缓存路径仍在，
    //   但它属于上一个任务，不能因为重新使能就把它重新拉起来。
    if (status_have_goal_ && !have_target_ && last_global_path_ && !last_global_path_->poses.empty())
    {
      RCLCPP_INFO(node_->get_logger(), "motion enabled: planning from cached /global_path");
      pathCallback(last_global_path_, /*is_resume=*/true);
      if (have_target_ && hasUsableGlobalTraj())
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::TargetStart, "MOTION_ENABLE");
      else
        RCLCPP_WARN(node_->get_logger(),
                    "motion enabled: cached /global_path did not yield a usable global traj; "
                    "waiting for a new one");
    }
    else if (status_have_goal_ && !have_target_ && have_resume_goal_)
    {
      RCLCPP_INFO(node_->get_logger(), "motion enabled: planning to cached goal");
      if (planGlobalFromWorldGoal(resume_goal_pt_))
      {
        resetGuideAttemptForNewPlanningContext("motion_cached_goal");
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::TargetStart, "MOTION_ENABLE");
        armPlannerStatus();
      }
      else
        RCLCPP_WARN(node_->get_logger(),
                    "motion enabled: cached goal did not yield a usable global traj; "
                    "waiting for a new goal");
    }

    // ③ 没有新的缓存目标：原任务仍有效，但局部轨迹在失能时已被静止轨迹替换。
    //    /motion_enabled=true 后不能解冻并继续执行静止轨迹，必须重新规划。
    //    若 pause 仍生效，保持暂停；若是真正的急停状态，交给既有恢复逻辑。
    else if (!externally_stopped_ && status_have_goal_ && have_target_ &&
             !status_is_stop_ && exec_state_ != EMERGENCY_STOP && exec_state_ != INIT)
    {
      RCLCPP_INFO(node_->get_logger(),
                  "motion enabled: replan current task from current odom");
      changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::InternalProgress, "MOTION_ENABLE");
    }
  }

  void SCANReplanFSM::publishCurrentTrajectory(bool final_segment)
  {
    auto info = &planner_manager_->local_data_;
    scan_planner_msgs::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;
    bspline.goal_id = goal_context_seq_;
    bspline.final_segment = final_segment;
    current_traj_is_final_segment_ = final_segment;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
      bspline.knots.push_back(knots(i));

    bspline_pub_->publish(bspline);
    publishLocalPath(info->position_traj_);
  }

  // 每个 tick 判定任务状态，按优先级发到 /local_planner/status：
  //   状态发生切换时【立即发布】；同一状态才按 1Hz 心跳。
  //
  // 【设计】status 只描述**任务生命周期**，只由事件驱动迁移（不做时间推断）：
  //   · error       ← 确定性不可恢复（连停车轨迹都分配失败）
  //   · failed      ← 任务终结且未成功（单发，清理完成后立即补 idle）
  //   · cancel      ← /mission/control=cancel 清理完当前任务（单发，清理完成后立即补 idle）
  //   · pause       ← 外部 /mission/control=pause（且确有任务在跑）
  //   · idle        ← 无目标 / 已到达
  //   · running     ← 有目标、未到达、未失败
  //   · goal_reached← 控制器确认最终到达，且 goal_id/traj_id 校验通过（单发）
  // 能自恢复的故障一律留在 running，用 problem 字段表达，不升级状态。
  //
  // 【可测试性】"该报哪个状态"与"要不要发"都是纯函数，见 task_status.h
  //   （computeTaskState / statusNeedsPublish，配 test/test_task_status.cpp）。
  //   本函数只把"控制器确认的有效性"算成布尔量，再调用它们。
  void SCANReplanFSM::updatePlannerStatus()
  {
    const rclcpp::Time now = node_->now();
    const bool heartbeat_due =
        status_heartbeat_hz_ > 1e-6 &&
        (now - status_last_pub_time_).seconds() >= 1.0 / status_heartbeat_hz_;

    // 到达等待只有在目标/轨迹/状态上下文仍有效时才有资格被消费；先结束失效的旧尝试，
    //   再刷新最终目标上下文，避免旧 GoalArrival 或旧等待影响本拍状态判断。
    ensureArrivalWaitContextValid("update_planner_status");

    // 先刷新最终目标上下文：目标变化/失效会让旧 GoalArrival 的 goal_id 自动失效。
    //   注意本函数在暂停/未使能门控之前执行，因此停止期间也必须保持上下文同步。
    refreshFinalGoalContext();

    TaskStatusInput in;
    in.fatal = status_fatal_;
    in.externally_stopped = externally_stopped_;
    in.has_task = status_have_goal_;
    in.task_failed = status_task_failed_;
    in.task_canceled = status_task_canceled_;
    in.reached = status_is_stop_;
    in.target_valid = status_target_valid_;

    // "有问题但可自恢复"：只用于 JSON 的 problem / problem_since_s，不参与状态判定。
    //   含 resume 重建重试——此时任务仍是 running，但上层应该能看出"它在重试"。
    const bool problem = isRecoverableProblem(
        replan_fail_count_ != 0, resume_rebuild_pending_, exec_state_ == EMERGENCY_STOP);

    // 任务到点只认控制器确认，而且必须存在一个仍有效的到达尝试：
    //   * 当前等待目标/轨迹/状态仍匹配当前上下文；
    //   * GoalArrival 的 goal_id / traj_id 与本次尝试锁定的值一致；
    //   * traj_id 仍是当前局部轨迹。
    //   没有有效等待时，不接受游离的旧确认，避免上一轮确认在等待结束后被误消费。
    const bool active_arrival_wait =
        hasFinalArrivalWait() || hasCloseToGoalWait();
    const bool controller_confirmed =
        active_arrival_wait && arrivalWaitContextValid() &&
        status_have_goal_ && !status_is_stop_ && controller_arrival_received_ &&
        controller_arrival_goal_id_ == arrival_wait_.goal_id &&
        controller_arrival_traj_id_ == arrival_wait_.traj_id &&
        planner_manager_ &&
        controller_arrival_traj_id_ ==
            static_cast<std::int64_t>(planner_manager_->local_data_.traj_id_);
    in.arrival_confirmed = controller_confirmed;

    // problem / problem_since_s 仅供 JSON 观察，不参与状态迁移。
    if (problem && status_have_goal_ && !status_is_stop_)
    {
      if (status_problem_since_.nanoseconds() == 0)
        status_problem_since_ = now;
    }
    else if (!problem)
    {
      status_problem_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
    }

    const TaskState state = computeTaskState(in);
    // pause 的名字可由参数覆盖（下游要兼容旧的状态名时改参数即可）
    const std::string name =
        (state == TaskState::Paused) ? status_name_paused_ : taskStateName(state);
    // 比较对象必须是"门控后的实际状态"，与 status_last_state_ 的存储口径一致，
    //   否则 disabled/paused 期间每 10 ms 都会被判成一次切换并重发。
    const std::string effective = gateStatusNameForStatus(name);

    bool published = true;
    if (statusNeedsPublish(effective, status_last_state_,
                           taskStateIsSingleShot(state), heartbeat_due))
      published = publishPlannerStatusSafe(name);

    // 【单发语义】failed 只有确认发出去之后才消费标记：发不出去（堆紧张）就留给下一拍补发。
    if (state == TaskState::Failed && published)
      status_task_failed_ = false;
    // cancel 同样是单发事件：确认发出后才清除标记，发不出去下一拍补发。
    if (state == TaskState::Canceled && published)
      status_task_canceled_ = false;
    // goal_reached 只有确认发出去之后才收口；与 failed 的单发语义保持一致。
    //   若本帧发布失败（堆紧张），下一拍仍会算出 GoalReached 并补发。
    if (state == TaskState::GoalReached && published)
    {
      status_is_stop_ = true;
      // 到达已确认：本次到达尝试（含目标/轨迹快照与控制器确认）整体结束，
      //   后续主循环负责清理任务并补发 idle。
      endArrivalWait("goal_reached");
    }

    // failed/cancel 的清理在进入本函数前已经完成（abandonMission/applyCancelCommand）；
    // 若本拍补发的是这两个单发事件，则事件成功后立即补 idle，不等下一拍。
    // goal_reached 由 execFSMCallback 在同一拍内调用 abandonMission 后补 idle。
    if (state == TaskState::Failed || state == TaskState::Canceled)
      publishIdleAfterSingleShot();
  }

  // 把 error 锁存施加到状态名上；未使能不再覆盖任务状态。
  std::string SCANReplanFSM::gateStatusName(const std::string &state) const
  {
    std::string out = state;
    // fatal 是进程内终态，优先级必须高于"未使能"；否则 error + 未使能时
    //   diagnostics/日志会显示 disabled，掩盖必须重启节点这一事实。
    if (status_fatal_)
      out = "error";
    else if (!motion_enabled_ && out != status_name_disabled_)
      out = status_name_disabled_;                 // 外部未使能
    return out;
  }

  // status 话题专用门控：disabled 不再作为任务状态上报，只保留 fatal 终态。
  // diagnostics / 日志仍使用 gateStatusName()，保持原有 enabled/disabled 信息。
  std::string SCANReplanFSM::gateStatusNameForStatus(const std::string &state) const
  {
    std::string out = state;
    if (status_fatal_)
      out = "error";
    return out;
  }

  // 把状态发到 /local_planner/status（std_msgs/String，内容为 JSON）；空串不发布。
  //   单发事件后的状态序列必须带 idle：正常情况下清理路径会立即调用
  //   publishIdleAfterSingleShot()；若那一帧发布失败，status_idle_required_ 会在
  //   下一次发布任何非 idle/error 状态前先补发 idle，避免 goal_reached/failed/cancel
  //   直接被下一条 running/cancel 覆盖。fatal error 保留最高优先级，不先插 idle。
  void SCANReplanFSM::publishPlannerStatus(const std::string &state)
  {
    if (state.empty())
      return;
    if (status_idle_required_ && !status_fatal_ &&
        state != taskStateName(TaskState::Idle) &&
        state != taskStateName(TaskState::Error))
    {
      publishPlannerStatusFrame(taskStateName(TaskState::Idle));
    }
    publishPlannerStatusFrame(state);
  }

  // 实际发布一帧状态；不改写单发事件后“必须出现 idle”的序列保证。
  void SCANReplanFSM::publishPlannerStatusFrame(const std::string &state)
  {
    if (state.empty())
      return;
    const std::string out = gateStatusNameForStatus(state);
    const rclcpp::Time now = node_->now();
    const bool changed = (out != status_last_state_);
    // state_since 只在真正发生状态切换时更新；同一状态的心跳沿用它。
    const rclcpp::Time state_since = changed ? now : status_state_since_;
    // 单发事件序号：只有 failed / goal_reached / cancel 占用序号；只有发布成功后才提交，
    //   这样发布失败时下一拍会用同一个序号重试，不会让订阅端看到两套编号。
    const bool is_event = (out == "failed" || out == "goal_reached" || out == "cancel");
    const uint64_t next_event_seq = event_seq_ + (is_event ? 1u : 0u);
    // 记账放在拼 JSON 之前：保证 failed / goal_reached 这一帧里的 fail_events /
    //   last_fail_reason 就是"本次事件"，而不是上一次的。
    //   极端情况下（拼串或发布抛 bad_alloc、由下一拍补发）计数可能多记 1 次——
    //   "宁可多记不可漏记"，与单发事件的可追溯性取一致。
    if (out == "failed")
    {
      ++task_fail_events_;
      last_fail_reason_ = replanFailureToString(status_reason_);
      last_fail_time_ = now;
    }
    else if (out == "goal_reached")
    {
      ++task_reached_events_;
      last_reached_time_ = now;
    }
    std_msgs::msg::String msg;
    msg.data = buildStatusJson(out, next_event_seq, state_since);
    status_pub_->publish(msg);
    status_last_pub_time_ = now;
    status_state_since_ = state_since;
    event_seq_ = next_event_seq;
    status_last_state_ = out;
    // 单发事件成功发出后进入“等待 idle”状态；下一次发布任何非 idle/error 状态前，
    //   publishPlannerStatus 会先补帧 idle；正常路径由清理代码立即补发并清零。
    status_idle_required_ = is_event;
  }

  // 单发事件清理完成后立即补发 idle。若补发失败，status_idle_required_ 保持为 true，
  //   下一次状态发布前由 publishPlannerStatus 兜底先发 idle。
  void SCANReplanFSM::publishIdleAfterSingleShot()
  {
    if (!status_idle_required_ || status_fatal_)
      return;
    (void)publishPlannerStatusSafe(taskStateName(TaskState::Idle));
  }

  // 发布状态，但把内存分配失败挡在 FSM 之外。
  //   进入 fatal 之后堆可能仍不可用（buildStatusJson 会拼接大量 std::string），
  //   而本函数每拍都可能被调用；异常一旦打穿定时器回调，整个节点会退出，
  //   与"fatal 后恒报 error、等人工重启"的语义不符。
  //   返回 false 表示这一帧没发出去，调用方据此决定是否保留单发标记以便下一拍补发。
  bool SCANReplanFSM::publishPlannerStatusSafe(const std::string &state)
  {
    try
    {
      publishPlannerStatus(state);
      return true;
    }
    catch (const std::bad_alloc &)
    {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                            "[fsm] event=status_publish_failed rid=%llu state=%s reason=bad_alloc",
                            static_cast<unsigned long long>(replan_rid_), state.c_str());
      return false;
    }
  }

  // 距 stamp 过去的秒数；未置位（0）时返回 0（供 JSON 里的事件年龄字段使用）。
  double SCANReplanFSM::ageSince(const rclcpp::Time &stamp) const
  {
    if (stamp.nanoseconds() == 0)
      return 0.0;
    return std::max(0.0, (node_->now() - stamp).seconds());
  }

  // “如果没有门控，本该报什么状态”：只读、无副作用，供 JSON 的 inner 字段使用。
  //   门控（未使能/暂停）期间用于诊断"本来应该是什么状态"。
  //   注意：这里只看稳定态，单发的 failed / goal_reached / cancel 不参与（它们不需要 inner）；
  //   与 updatePlannerStatus 共用同一个纯函数，避免两套判定各自漂移。
  std::string SCANReplanFSM::statusInnerState() const
  {
    TaskStatusInput in;
    in.fatal = status_fatal_;
    in.has_task = status_have_goal_;
    in.reached = status_is_stop_;
    in.target_valid = true;  // inner 不区分"目标尚未换算"，两种都报 running
    return taskStateName(computeTaskState(in));
  }

  std::string SCANReplanFSM::buildStatusJson(const std::string &state, uint64_t event_seq,
                                             const rclcpp::Time &state_since)
  {
    std::string msgs = "[]";
    if (state == "error" || state == "failed")
    {
      std::string arr = "[";
      for (size_t i = 0; i < status_reasons_.size(); ++i)
      {
        if (i > 0)
          arr += ",";
        arr += "\"";
        arr += replanFailureToString(status_reasons_[i]);
        arr += "\"";
      }
      arr += "]";
      msgs = arr;
    }
    std::string inner = statusInnerState();
    // 故障持续时长（秒）：problem 由"有失败计数或处于急停"定义。
    //   上层可据此自行决定"多久不恢复该报警"——状态话题本身不做时间推断。
    const bool problem = isRecoverableProblem(
        replan_fail_count_ != 0, resume_rebuild_pending_, exec_state_ == EMERGENCY_STOP);
    double problem_since_s = 0.0;
    if (problem && status_problem_since_.nanoseconds() != 0)
      problem_since_s = std::max(0.0, (node_->now() - status_problem_since_).seconds());

    std::string json = "{\"state\":\"" + state + "\",\"msgs\":" + msgs;
    // 状态/任务/事件编号：用于上层区分"同一个 running 持续多久"和"这是第几次事件"。
    json += ",\"state_since_s\":" + std::to_string(ageSince(state_since));
    json += ",\"task_id\":" + std::to_string(task_seq_);
    json += ",\"event_seq\":" + std::to_string(event_seq);
    json += ",\"enabled\":" + std::string(motion_enabled_ ? "true" : "false");
    json += ",\"paused\":" + std::string(externally_stopped_ ? "true" : "false");
    json += ",\"latched\":" + std::string(status_fatal_ ? "true" : "false");
    // 进入终态 error 后已经过了多久（未进入时为 0）：便于上层区分"刚挂"和"挂很久"
    const double fatal_age_s =
        (status_fatal_ && status_fatal_since_.nanoseconds() != 0)
            ? std::max(0.0, (node_->now() - status_fatal_since_).seconds())
            : 0.0;
    json += ",\"fatal_since_s\":" + std::to_string(fatal_age_s);
    json += ",\"problem\":" + std::string(problem ? "true" : "false");
    json += ",\"problem_since_s\":" + std::to_string(problem_since_s);
    json += ",\"have_goal\":" + std::string(status_have_goal_ ? "true" : "false");
    json += ",\"rid\":" + std::to_string(replan_rid_);
    json += ",\"traj_id\":" + std::to_string(planner_manager_ ? planner_manager_->local_data_.traj_id_ : -1);
    json += ",\"replan_fail\":" + std::to_string(replan_fail_count_);
    json += ",\"last_reason\":\"" + std::string(replanFailureToString(status_reason_)) + "\"";
    json += ",\"degrade\":" + std::to_string(degrade_count_);
    json += ",\"plan_ms_last\":" + std::to_string(plan_ms_last_);
    // 单发事件的粘性记录：failed / goal_reached 只发一帧，晚订阅者也能从这里看到
    json += ",\"fail_events\":" + std::to_string(task_fail_events_);
    json += ",\"last_fail_reason\":\"" + last_fail_reason_ + "\"";
    json += ",\"last_fail_age_s\":" + std::to_string(ageSince(last_fail_time_));
    json += ",\"reached_events\":" + std::to_string(task_reached_events_);
    json += ",\"last_reached_age_s\":" + std::to_string(ageSince(last_reached_time_));
    json += ",\"inner\":\"" + inner + "\"";
    json += "}";
    return json;
  }

  void SCANReplanFSM::recordReplanResult(bool ok, ReplanFailure reason, double ms)
  {
    ++replan_total_;
    if (ok)
      ++replan_ok_;
    else
    {
      const ReplanFailure r = (reason == ReplanFailure::NONE) ? ReplanFailure::UNKNOWN : reason;
      const size_t idx = static_cast<size_t>(r);
      if (idx < failure_counts_.size()) ++failure_counts_[idx];
    }
    plan_ms_last_ = ms;
    plan_ms_sum_ += ms;
    ++plan_ms_n_;
    if (ms > plan_ms_max_) plan_ms_max_ = ms;
    plan_ms_window_.push_back(ms);
    while (plan_ms_window_.size() > 100) plan_ms_window_.pop_front();
  }

  std::string SCANReplanFSM::buildFailureCountsJson() const
  {
    std::string out = "{";
    bool first = true;
    for (size_t i = 0; i < failure_counts_.size(); ++i)
    {
      if (failure_counts_[i] == 0) continue;
      const char *name = replanFailureToString(static_cast<ReplanFailure>(i));
      if (!name || !*name) continue;
      if (!first) out += ",";
      first = false;
      out += "\"" + std::string(name) + "\":" + std::to_string(failure_counts_[i]);
    }
    out += "}";
    return out;
  }

  std::string SCANReplanFSM::buildDiagnosticsJson()
  {
    const double avg = plan_ms_n_ ? plan_ms_sum_ / static_cast<double>(plan_ms_n_) : 0.0;
    std::string json = "{\"state\":\"" + gateStatusName(statusInnerState()) + "\"";
    // 终态标记：与 /local_planner/status 的 latched / fatal_since_s 保持同一口径，
    //   便于仪表盘只订阅一个话题也能判断"是否必须重启"。
    json += ",\"fatal\":" + std::string(status_fatal_ ? "true" : "false");
    // 与 /local_planner/status 同口径的状态/任务/事件编号
    json += ",\"state_since_s\":" + std::to_string(ageSince(status_state_since_));
    json += ",\"task_id\":" + std::to_string(task_seq_);
    json += ",\"event_seq\":" + std::to_string(event_seq_);
    // 与 /local_planner/status 同口径的粘性事件记录
    json += ",\"fail_events\":" + std::to_string(task_fail_events_);
    json += ",\"last_fail_reason\":\"" + last_fail_reason_ + "\"";
    json += ",\"reached_events\":" + std::to_string(task_reached_events_);
    json += ",\"rid\":" + std::to_string(replan_rid_);
    json += ",\"traj_id\":" + std::to_string(planner_manager_ ? planner_manager_->local_data_.traj_id_ : -1);
    json += ",\"replans\":" + std::to_string(replan_total_);
    json += ",\"replan_ok\":" + std::to_string(replan_ok_);
    json += ",\"replan_fail\":" + std::to_string(replan_total_ - replan_ok_);
    json += ",\"degrade\":" + std::to_string(degrade_count_);
    json += ",\"last_reason\":\"" + std::string(replanFailureToString(status_reason_)) + "\"";
    json += ",\"plan_ms_last\":" + std::to_string(plan_ms_last_);
    json += ",\"plan_ms_avg\":" + std::to_string(avg);
    json += ",\"plan_ms_max\":" + std::to_string(plan_ms_max_);
    json += ",\"failures\":" + buildFailureCountsJson();
    json += "}";
    return json;
  }

  void SCANReplanFSM::logRunSummary(const char *event)
  {
    const double uptime = start_wall_time_.nanoseconds() == 0
                              ? 0.0
                              : (node_->now() - start_wall_time_).seconds();
    const double avg = plan_ms_n_ ? plan_ms_sum_ / static_cast<double>(plan_ms_n_) : 0.0;
    RCLCPP_INFO(node_->get_logger(),
                "[sys] event=%s uptime=%.1fs state=%s replans=%llu ok=%llu fail=%llu "
                "degrade=%llu last_reason=%s "
                "plan_ms_last=%.1f avg=%.1f max=%.1f",
                event, uptime, gateStatusName(statusInnerState()).c_str(),
                static_cast<unsigned long long>(replan_total_),
                static_cast<unsigned long long>(replan_ok_),
                static_cast<unsigned long long>(replan_total_ - replan_ok_),
                static_cast<unsigned long long>(degrade_count_),
                replanFailureToString(status_reason_), plan_ms_last_, avg, plan_ms_max_);
  }

  void SCANReplanFSM::updateHealthSummary()
  {
    if (!node_)
      return;
    const rclcpp::Time now = node_->now();
    if (diagnostics_pub_ &&
        (last_diag_pub_time_.nanoseconds() == 0 || (now - last_diag_pub_time_).seconds() >= 1.0))
    {
      // buildDiagnosticsJson() 同样要拼接大量字符串；fatal 期间堆可能仍不可用，
      //   异常若打穿定时器回调会让节点直接退出，与"恒报 error、等人工重启"的语义冲突。
      //   诊断漏发一帧无所谓，状态话题（Safe 版发布）才是契约。
      try
      {
        std_msgs::msg::String msg;
        msg.data = buildDiagnosticsJson();
        diagnostics_pub_->publish(msg);
      }
      catch (const std::bad_alloc &)
      {
        RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                              "[fsm] event=diagnostics_publish_failed rid=%llu reason=bad_alloc",
                              static_cast<unsigned long long>(replan_rid_));
      }
      last_diag_pub_time_ = now;
    }
    if (last_health_log_time_.nanoseconds() == 0 || (now - last_health_log_time_).seconds() >= 10.0)
    {
      logRunSummary("health");
      last_health_log_time_ = now;
    }
  }


  // 记录一次失败原因：设为当前原因，并把新出现的原因累积到本次 error 的原因列表里
  void SCANReplanFSM::setStatusReason(ReplanFailure r)
  {
    if (r != status_reason_ && r != ReplanFailure::NONE)
      RCLCPP_INFO(node_->get_logger(), "[diag] rid=%llu stage=status event=reason reason=%s replan_fail=%d",
                  static_cast<unsigned long long>(replan_rid_), replanFailureToString(r), replan_fail_count_);
    status_reason_ = r;
    if (r == ReplanFailure::NONE || replanFailureIsBenign(r))
      return;
    if (std::find(status_reasons_.begin(), status_reasons_.end(), r) == status_reasons_.end())
      status_reasons_.push_back(r);
  }

  // 任务控制回调：/mission/control → pause / resume / cancel
  void SCANReplanFSM::missionControlCallback(const std_msgs::msg::String::ConstSharedPtr &msg)
  {
    if (!msg)
      return;

    // 【进程内终态】进入 error 后不再响应任务控制命令：
    //   此时 FSM 已完全停手（execFSMCallback / checkCollisionCallback 都 early-return），
    //   而"必须重启节点"的终态不该再被外部控制改动。
    if (status_fatal_)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[fsm] event=mission_control_ignored reason=fatal cmd=%s",
                           msg->data.c_str());
      return;
    }

    // 只有"确实存在可控制的任务"时才接受命令。仅看 status_have_goal_ 不够：
    //   status_is_stop_/task_failed_/task_canceled_ 属于单发收尾标记，不能算活动任务；
    //   idle 下没有任务时 cancel 必须被忽略，否则会凭空产生 idle→cancel。
    const bool active_task =
        status_have_goal_ && !status_is_stop_ &&
        !status_task_failed_ && !status_task_canceled_;

    if (msg->data == "pause")
    {
      if (active_task && !externally_stopped_)
        applyPauseCommand();
    }
    else if (msg->data == "resume")
    {
      if (active_task && externally_stopped_)
        applyResumeCommand();
    }
    else if (msg->data == "cancel")
    {
      // cancel 只允许在 running/pause（活动任务）下生效；结束当前任务并清除暂停。
      //   fatal 时前面已忽略；idle/单发状态/重复 cancel 不允许生成 cancel 事件。
      if (active_task)
        applyCancelCommand();
      else
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "[fsm] event=mission_control_ignored reason=no_active_task cmd=cancel");
    }
  }

  // 外部 pause：保留当前任务上下文，切到急停状态，并复用急停处理的前半段
  //   生成并发布原地静止轨迹。暂停期间由 externally_stopped_ 门控阻断主循环，
  //   不进入 EMERGENCY_STOP 的自动恢复、fail_safe 或超时逻辑。
  void SCANReplanFSM::applyPauseCommand()
  {
    externally_stopped_ = true;
    flag_escape_emergency_ = true;
    changeFSMExecState(EMERGENCY_STOP, FsmTransitionCause::Pause, "PAUSE");
    if (have_odom_)
      emitEmergencyStopIfPending();
    else
      flag_escape_emergency_ = false;
    resetControllerArrival();
    if (status_have_goal_)
      publishPlannerStatus(status_name_paused_);
    RCLCPP_WARN(node_->get_logger(),
                "External PAUSE: stop trajectory published, FSM state=EMERGENCY_STOP");
  }

  // 外部 resume：解除暂停门控并切回 GEN_NEW_TRAJ。
  //   当前任务的全局参考、目标与局部轨迹均保留；GEN_NEW_TRAJ 现有逻辑会从
  //   真机当前 odom 位置重新生成新轨迹，不使用急停的恢复/超时分支。
  void SCANReplanFSM::applyResumeCommand()
  {
    externally_stopped_ = false;
    changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::Resume, "RESUME");
    if (status_have_goal_)
      publishPlannerStatus("running");
    RCLCPP_INFO(node_->get_logger(),
                "External RESUME: pause gating cleared, FSM state=GEN_NEW_TRAJ");
  }

  // 外部 cancel：先复用急停前半段发送静止轨迹（clear_trajectory=true，
  //   控制器收到后不执行该轨迹，直接清除当前轨迹并进入 no_traj），
  //   再清除当前任务与规划状态，最后切到 WAIT_TARGET 并单发上报 cancel。
  //   不进入急停恢复/超时分支。
  void SCANReplanFSM::applyCancelCommand()
  {
    flag_escape_emergency_ = true;
    changeFSMExecState(EMERGENCY_STOP, FsmTransitionCause::CancelStart, "CANCEL");
    if (have_odom_)
      emitEmergencyStopIfPending(/*clear_trajectory=*/true);
    else
      flag_escape_emergency_ = false;

    // 停车轨迹都发不出去时已进入进程内 error，不能用 cancel 覆盖终态。
    if (status_fatal_)
      return;

    externally_stopped_ = false;
    have_target_ = false;
    have_new_target_ = false;
    trigger_ = false;
    need_hover_stop_ = false;
    fallback_stop_recovery_ = false;
    current_traj_is_final_segment_ = false;
    memory_error_latched_ = false;

    status_have_goal_ = false;
    status_target_valid_ = false;
    status_is_stop_ = false;
    status_task_failed_ = false;
    status_problem_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
    status_reason_ = ReplanFailure::NONE;
    status_reasons_.clear();
    replan_fail_count_ = 0;

    resetControllerArrival();
    resetReferenceTfStopState();
    clearResumeLatch();
    clearMissionGoalState();

    // 清全局参考轨迹与目标/局部执行上下文（地图保留）。
    planner_manager_->global_data_.global_duration_ = 0.0;
    planner_manager_->global_data_.last_progress_time_ = 0.0;
    planner_manager_->global_data_.local_traj_.clear();
    planner_manager_->global_data_.local_start_time_ = -1.0;
    planner_manager_->global_data_.local_end_time_ = -1.0;
    planner_manager_->global_data_.time_increase_ = 0.0;
    planner_manager_->global_data_.last_time_inc_ = 0.0;
    planner_manager_->local_data_.duration_ = 0.0;
    planner_manager_->local_data_.start_time_ =
        rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());

    reference_end_pt_.setZero();
    end_pt_.setZero();
    end_vel_.setZero();
    mission_goal_pt_.setZero();
    local_target_pt_.setZero();
    local_target_vel_.setZero();
    local_target_is_traj_end_ = false;
    start_pt_.setZero();
    start_vel_.setZero();
    start_acc_.setZero();
    status_goal_ref_.setZero();
    planning_reference_to_world_.setIdentity();
    global_frame_is_world_ = false;
    resume_goal_pt_.setZero();
    have_resume_goal_ = false;
    last_target_failure_ = ReplanFailure::NONE;

    if (isWaypointSequenceMode())
    {
      active_waypoints_.clear();
      current_wp_ = 0;
    }

    changeFSMExecState(WAIT_TARGET, FsmTransitionCause::CancelDone, "CANCEL");

    // cancel 与 failed / goal_reached 一样是单发事件：立即发出一次，
    //   发布成功才清标记；失败则下一拍由 updatePlannerStatus() 补发。
    status_task_canceled_ = true;
    if (publishPlannerStatusSafe("cancel"))
      status_task_canceled_ = false;
    // 单发事件后立即补 idle；此时任务已经清空、相关标记已落定，idle 帧不会带
    //   尚未完成的旧任务状态。补发失败则由 status_idle_required_ 兜底。
    publishIdleAfterSingleShot();

    RCLCPP_WARN(node_->get_logger(),
                "External CANCEL: trajectories/task cleared, FSM state=WAIT_TARGET");
  }

  // 重建本任务的全局参考轨迹（resume 首次尝试与"resume 重建重试"共用，保证判定一致）。
  //   ① 重放缓存的外部 Path：判据只看"这条路径自己的坐标系能否换算"（它永远是参考系下的），
  //      不能看 global_frame_is_world_（那描述的是当前 global_data_）；
  //   ② world 系路径快照：不依赖 TF；
  //   ③ 锁存的任务目标：mode1/2 的主路径，也覆盖前两级都失败的情况。
  bool SCANReplanFSM::rebuildTaskTarget()
  {
    // 只有"确有任务"或"暂停期间确实收到新路径"时，last_global_path_ 才属于待恢复任务。
    //   任务结束后的旧路径不能参与重建（否则 idle pause→resume 会把旧任务拉起来）。
    const bool path_belongs_to_task = status_have_goal_ || pending_path_;
    bool ref_tf_ok = true;
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH && last_global_path_ && path_belongs_to_task)
    {
      // 用缓存路径自己的坐标系探测：reference_frame_id_ 记的是"当前在跑的那条路径"，
      //   而这里要判断的恰恰是"另一条还没被应用的路径"。
      Eigen::Isometry3d unused;
      ref_tf_ok = lookupTransformToWorld(last_global_path_->header.frame_id, unused);
    }
    if (path_belongs_to_task && last_global_path_ && !last_global_path_->poses.empty() && ref_tf_ok)
    {
      RCLCPP_INFO(node_->get_logger(), "External RESUME: rebuilding from cached /global_path");
      // is_resume=true：同一个任务继续；是否重置任务级目标状态由 goal_changed 决定
      pathCallback(last_global_path_, /*is_resume=*/true);
      // 必须同时确认"参考轨迹可用"且"目标已换算到 world 系"，
      // 否则 getLocalTarget 会在 duration<=0 或 TF 不可用时退化。
      if (have_target_ && hasUsableGlobalTraj() && status_target_valid_)
        return true;
      RCLCPP_WARN(node_->get_logger(),
                  "External RESUME: cached /global_path produced no usable global traj; "
                  "trying world-frame snapshot / latched goal");
    }

    if (resume_waypoints_.size() >= 2)
    {
      RCLCPP_INFO(node_->get_logger(),
                  "External RESUME: rebuilding from world-frame waypoint snapshot (%zu pts)",
                  resume_waypoints_.size());
      if (planGlobalFromWorldWaypoints(resume_waypoints_))
        return true;
    }

    if (have_resume_goal_)
    {
      RCLCPP_INFO(node_->get_logger(),
                  "External RESUME: rebuilding to latched goal (%.2f,%.2f,%.2f)",
                  resume_goal_pt_(0), resume_goal_pt_(1), resume_goal_pt_(2));
      if (planGlobalFromWorldGoal(resume_goal_pt_))
        return true;
    }
    return false;
  }

  // 若 resume 时机器人已停在锁存目标附近：进入"等待控制器最终确认"，
  // 而不是由 FSM 自行宣布到达。dist≈0 时再造全局轨迹只会得到零时长轨迹
  // （hasUsableGlobalTraj 为假），会被误判成"恢复失败"。
  bool SCANReplanFSM::resumeAsArrivalIfAtGoal()
  {
    if (!have_resume_goal_)
      return false;
    if ((resume_goal_pt_.head<2>() - odom_pos_.head<2>()).norm() >= resume_goal_tol_)
      return false;
    // mode2 中间航点：到达它只意味着"去下一个航点"，不是任务最终到达。
    //   旧逻辑会把中间航点当成任务目标判定并在到点后结束整个任务；这里改为
    //   直接推进到下一个航点，继续由 FSM 管航点序列。
    if (isWaypointSequenceMode() &&
        current_wp_ + 1 < static_cast<int>(active_waypoints_.size()))
    {
      const int next_wp = current_wp_ + 1;
      RCLCPP_INFO(node_->get_logger(),
                  "External RESUME: within %.2fm of waypoint %d/%zu; advancing to waypoint %d",
                  resume_goal_tol_, current_wp_ + 1, active_waypoints_.size(), next_wp + 1);
      current_wp_ = next_wp;
      if (planNextWaypoint())
      {
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::Resume, "RESUME_WAYPOINT");
        armPlannerStatus();
        return true;
      }
      current_wp_ = next_wp - 1;
      return false;
    }
    RCLCPP_INFO(node_->get_logger(),
                "External RESUME: within %.2fm of the final goal; waiting for controller confirmation",
                resume_goal_tol_);
    mission_goal_pt_ = resume_goal_pt_;
    // 不动 status_goal_ref_/status_goal_valid_：那两个字段在 mode3 下是参考系口径，
    //   写入 world 点会污染后续 pathCallback 的"目标是否变了"比较。
    status_target_valid_ = true;
    status_is_stop_ = false;
    changeFSMExecState(EXEC_TRAJ, FsmTransitionCause::Resume, "RESUME_ARRIVED");
    // armPlannerStatus 会清等待状态，因此必须在它之后置位。
    armPlannerStatus();
    // resume 是任务回调/恢复流程中的新尝试：先把最新目标上下文发布出去，
    //   再创建到达等待。否则下一拍 refresh 会因 goal_id 改变而结束刚建立的等待。
    refreshFinalGoalContext();

    // 平面位置已在最终目标容差内：只等待控制器确认；
    // 不发送原地停车轨迹。
    beginCloseToGoalWait("resume_arrived");
    return true;
  }

  // 用 world 系航点直接拟合全局参考轨迹（resume 第 2 级）。
  //   global_data_ 里存的就是 world 系轨迹，因此置 global_frame_is_world_，
  //   后续 getLocalTarget / monitorReferenceTransform 跳过参考系变换（避免双重变换）。
  bool SCANReplanFSM::planGlobalFromWorldWaypoints(const std::vector<Eigen::Vector3d> &waypoints)
  {
    if (!planner_manager_ || waypoints.size() < 2)
      return false;

    // 这是一次新的目标重建：旧 target_valid/旧控制器确认立即失效。
    invalidateTaskTarget();

    // 起点用机器人当前实测位置：暂停期间它可能动过/被推过。
    //   快照里"离当前位置最近的那个点"之后的点作为后续航点，避免先倒回路径起点。
    size_t nearest = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < waypoints.size(); ++i)
    {
      const double d = (waypoints[i].head<2>() - odom_pos_.head<2>()).squaredNorm();
      if (d < best)
      {
        best = d;
        nearest = i;
      }
    }
    std::vector<Eigen::Vector3d> rest(waypoints.begin() + nearest + 1, waypoints.end());
    if (rest.empty())
      return false;

    // 起点用机器人当前实测位置，并且必须写回成员：随后的
    //   adjustGlobalTargetIfOccupied 会用 start_pt_/start_vel_/
    //   start_acc_ 重建全局轨迹，留着上一个任务的起点会造出一条从旧起点出发的路径。
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    const bool ok = planner_manager_->planGlobalTrajWaypoints(
        start_pt_, start_vel_, start_acc_, rest,
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    if (!ok)
      return false;

    global_frame_is_world_ = true;
    planner_manager_->setReferenceTransform(Eigen::Isometry3d::Identity());

    // 目标：优先用锁存的任务目标（与最终目标同口径），否则用快照末点
    end_pt_ = have_resume_goal_ ? resume_goal_pt_ : waypoints.back();
    end_vel_.setZero();
    reference_end_pt_ = end_pt_;  // world 系即参考系
    have_target_ = true;
    have_new_target_ = true;
      mission_goal_pt_ = end_pt_;

    // 目标仍可能落在障碍里 → 走一遍既有的降级/截断处理。
    //   返回 false = 整条轨迹都找不到可站的点，恢复失败（交给调用方按任务失败收尾）；
    //   原来忽略返回值，会出现"resume 成功但整段轨迹不可用"的假成功。
    if (!adjustGlobalTargetIfOccupied())
      return false;
    if (!hasUsableGlobalTraj())
      return false;
    // 只有"规划成功 + 目标检查成功 + 全局轨迹可用"后才认为目标可发布为最终目标。
    status_target_valid_ = true;
    return true;
  }

  // 用 world 系目标重建全局参考轨迹（resume 第 3 级；mode1/2 的主路径）。
  bool SCANReplanFSM::planGlobalFromWorldGoal(const Eigen::Vector3d &goal_pt)
  {
    if (!planner_manager_)
      return false;

    // 这是一次新的目标重建：旧 target_valid/旧控制器确认立即失效，
    //   只有 planGlobalTraj + 目标检查都成功后才重新置 true。
    invalidateTaskTarget();

    // 起点用当前实测状态（暂停期间机器人可能已经动过/被推过），并且必须写回成员：
    //   随后的 adjustGlobalTargetIfOccupied 会用
    //   start_pt_/start_vel_/start_acc_ 重建全局轨迹。
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    // world 系目标：参考系就是 world，跳过后续的 TF 换算
    global_frame_is_world_ = true;
    planner_manager_->setReferenceTransform(Eigen::Isometry3d::Identity());

    end_pt_ = goal_pt;
    end_vel_.setZero();
    reference_end_pt_ = goal_pt;
    if (!planner_manager_->planGlobalTraj(start_pt_, start_vel_, start_acc_, end_pt_,
                                         Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()))
      return false;

    have_target_ = true;
    have_new_target_ = true;
      mission_goal_pt_ = end_pt_;

    // 目标仍可能落在障碍里 → 走一遍既有的降级/截断处理；
    //   返回 false = 整条轨迹都找不到可站的点，恢复失败。
    if (!adjustGlobalTargetIfOccupied())
      return false;
    if (!hasUsableGlobalTraj())
      return false;
    // 只有"规划成功 + 目标检查成功 + 全局轨迹可用"后才认为目标可发布为最终目标。
    status_target_valid_ = true;
    return true;
  }

  // 从里程计的姿态里取出“偏航角 yaw”（即机器人朝哪个方向）。
  double SCANReplanFSM::getOdomYaw() const
  {
    // 取旋转矩阵第一列，即机器人朝向在水平面的投影
    Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
    // 投影太小（数值退化）→ 无法判断，返回 0
    if (heading.head<2>().squaredNorm() < 1e-8)
      return 0.0;
    // 用 atan2 求出偏航角
    return std::atan2(heading(1), heading(0));
  }

  // 用“从 from 指向 to 的这段线段”来估计朝向。
  // 因为碰撞检测要知道机器人朝哪个方向（机器人是前后两个圆柱），
  // 所以凡是查障碍都要带上一个 yaw，这个函数就是用来算 yaw 的。
  double SCANReplanFSM::estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    // 用 from→to 的水平方向作为朝向
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    // 两点几乎重合 → 退回用里程计的朝向
    if (diff.squaredNorm() < 1e-8)
      return getOdomYaw();
    return std::atan2(diff(1), diff(0));
  }

  // 发布机器人自身外形：在 RViz 里画前后两个半透明圆柱，
  // 它俩就是碰撞检测所用的“机器人形状”。
  void SCANReplanFSM::publishSelfInflationMarker()
  {
    // 读取半径和上下膨胀高度（都保证非负）
    const double radius = std::max(0.0, self_double_cylinder_radius_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    // 圆柱总高度（至少 1 毫米，避免退化成 0）
    const double height = std::max(1e-3, z_up + z_down);

    // 新建一个 Marker（RViz 里的可视化图元）
    visualization_msgs::msg::Marker marker;
    // 坐标框架：参数里没配就用 world
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    // 时间戳
    marker.header.stamp = node_->now() - rclcpp::Duration::from_seconds(0.1);
    marker.ns = "self_inflation";
    // 形状选圆柱；动作是“添加/更新”
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    // 尺寸：直径 × 直径 × 高度
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = height;
    // 颜色：浅蓝、半透明
    marker.color.r = 0.1;
    marker.color.g = 0.6;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    // 生命周期 2 秒：既要“过期自动消失，避免残影”，又不能短到在重规划期间
    // 被 RViz 判为过期（marker 由里程计回调发出，若规划占住执行器，回调会短暂停顿，
    // 0.2 秒会因此整块闪掉）。2 秒足以跨过规划停顿，规划器退出后也会自动消失。
    marker.lifetime = rclcpp::Duration::from_seconds(2.0);

    // 圆柱中心：机器人位置，高度方向按上下膨胀不对称做补偿
    Eigen::Vector3d center = odom_pos_;
    center(2) += 0.5 * (z_up - z_down);

    // 沿朝向方向，算出“前圆柱”和“后圆柱”的圆心
    Eigen::Vector3d heading(std::cos(getOdomYaw()), std::sin(getOdomYaw()), 0.0);
    Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

    // 先发布前圆柱
    marker.id = 0;
    marker.pose.position.x = front(0);
    marker.pose.position.y = front(1);
    marker.pose.position.z = front(2);
    self_inflation_pub_->publish(marker);

    // 再发布后圆柱
    marker.id = 1;
    marker.pose.position.x = rear(0);
    marker.pose.position.y = rear(1);
    marker.pose.position.z = rear(2);
    self_inflation_pub_->publish(marker);
  }

  // 发布“倾斜双圆柱 + 姿态轴线 + 角度文字”，用于确认姿态数据/轴向是否正确。
  // 与检测窗口（self_inflation）使用独立命名空间和颜色，不参与碰撞查询。
  void SCANReplanFSM::publishBodyPoseVisualization()
  {
    auto map = planner_manager_->grid_map_;
    if (!map)
      return;

    const Eigen::Quaterniond q = map->getBodyQuaternion();
    const Eigen::Matrix3d R = q.toRotationMatrix();
    const Eigen::Vector3d fwd = R.col(0);
    const Eigen::Vector3d up = R.col(2);

    const double radius = std::max(0.0, self_double_cylinder_radius_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    const double height = std::max(1e-3, z_up + z_down);
    const double zshift = 0.5 * (z_up - z_down);
    const double off = self_double_cylinder_offset_;

    // 一轮只发一条 MarkerArray：队列不会只收到其中一半，避免圆柱间歇消失。
    visualization_msgs::msg::MarkerArray arr;

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    marker.header.stamp = node_->now() - rclcpp::Duration::from_seconds(0.1);
    marker.ns = "body_pose_visual";
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.x = q.x();
    marker.pose.orientation.y = q.y();
    marker.pose.orientation.z = q.z();
    marker.pose.orientation.w = q.w();
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = height;
    // 与 self_inflation 一致：跨过规划停顿，避免整块闪掉
    marker.lifetime = rclcpp::Duration::from_seconds(2.0);

    // 按俯仰角分档着色（第一版）
    const double pitch_deg = std::abs(map->getBodyPitch()) * 180.0 / M_PI;
    if (pitch_deg < 10.0)
    {
      marker.color.r = 0.35; marker.color.g = 0.80; marker.color.b = 0.85;
    }
    else if (pitch_deg < 20.0)
    {
      marker.color.r = 0.95; marker.color.g = 0.75; marker.color.b = 0.25;
    }
    else
    {
      marker.color.r = 0.92; marker.color.g = 0.42; marker.color.b = 0.30;
    }
    marker.color.a = 0.30;

    // 两个倾斜圆柱：整个组件随机身旋转，长轴仍沿机体上方向
    for (int i = 0; i < 2; ++i)
    {
      const double s = (i == 0) ? 1.0 : -1.0;
      const Eigen::Vector3d c = odom_pos_ + s * off * fwd + zshift * up;
      marker.id = 10 + i;
      marker.pose.position.x = c(0);
      marker.pose.position.y = c(1);
      marker.pose.position.z = c(2);
      arr.markers.push_back(marker);
    }

    // 姿态轴线
    {
      visualization_msgs::msg::Marker axis;
      axis.header = marker.header;
      axis.ns = "body_pose_visual";
      axis.id = 12;
      axis.type = visualization_msgs::msg::Marker::LINE_STRIP;
      axis.action = visualization_msgs::msg::Marker::ADD;
      axis.pose.orientation.w = 1.0;
      axis.scale.x = 0.015;
      axis.color.r = 1.0;
      axis.color.g = 0.55;
      axis.color.b = 0.10;
      axis.color.a = 1.0;
      axis.lifetime = marker.lifetime;
      const Eigen::Vector3d a = odom_pos_ - (off + radius) * fwd + zshift * up;
      const Eigen::Vector3d b = odom_pos_ + (off + radius) * fwd + zshift * up;
      geometry_msgs::msg::Point pa;
      pa.x = a(0); pa.y = a(1); pa.z = a(2);
      geometry_msgs::msg::Point pb;
      pb.x = b(0); pb.y = b(1); pb.z = b(2);
      axis.points.push_back(pa);
      axis.points.push_back(pb);
      arr.markers.push_back(axis);
    }

    // 角度文字：贴在前圆柱上方，逐帧随 MarkerArray 发布
    {
      visualization_msgs::msg::Marker text;
      text.header = marker.header;
      text.ns = "body_pose_visual";
      text.id = 13;
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.orientation.w = 1.0;
      const double text_h = 0.09;
      // 前圆柱中心 → 顶端 → 文字中心（留 3 cm 间隙）
      const Eigen::Vector3d c = odom_pos_ + off * fwd
          + (zshift + 0.5 * height + 0.5 * text_h + 0.03) * up;
      text.pose.position.x = c(0);
      text.pose.position.y = c(1);
      text.pose.position.z = c(2);
      text.scale.z = text_h;
      text.color.r = 1.0;
      text.color.g = 0.90;
      text.color.b = 0.20;
      text.color.a = 1.0;
      text.lifetime = marker.lifetime;
      char buf[128];
      std::snprintf(buf, sizeof(buf), "pitch: %+.1f°　　roll: %+.1f°",
                    map->getBodyPitch() * 180.0 / M_PI,
                    map->getBodyRoll() * 180.0 / M_PI);
      text.text = buf;
      arr.markers.push_back(text);
    }

    body_pose_visual_pub_->publish(arr);
  }

  // GEN_NEW_TRAJ 的初值策略：首次 kGuide，消费后本上下文内走 kRandom。
  //   只有真实的计划上下文复位才能重新给 guide，同状态调用不会改变这里。
  ReplanInitMode SCANReplanFSM::nextGenerationInitMode()
  {
    if (guide_attempted_for_current_reference_)
      return ReplanInitMode::kRandom;
    guide_attempted_for_current_reference_ = true;
    return ReplanInitMode::kGuide;
  }

  // 开始一轮新的局部轨迹生成上下文：归还 guide 的首次尝试机会。
  //   reason 仅用于诊断；不影响状态机的其他字段。
  void SCANReplanFSM::resetGuideAttemptForNewPlanningContext(const char *reason)
  {
    const bool was_attempted = guide_attempted_for_current_reference_;
    guide_attempted_for_current_reference_ = false;
    if (was_attempted)
      RCLCPP_DEBUG(node_->get_logger(),
                   "[fsm] event=guide_attempt_reset reason=%s", reason ? reason : "unknown");
  }

  // 急停处理的前半段：需要时生成并发布一次静止急停轨迹。
  //   只在 flag_escape_emergency_ 为 true（表示还没有发送过）时执行；
  //   发送后立即清零，避免同一轮急停重复发轨迹。
  bool SCANReplanFSM::emitEmergencyStopIfPending(bool clear_trajectory)
  {
    if (!flag_escape_emergency_)
      return false;

    callEmergencyStop(odom_pos_, clear_trajectory);
    flag_escape_emergency_ = false;
    return true;
  }

  // 切换状态（例如 GEN_NEW_TRAJ → EXEC_TRAJ），同时打印一行日志。
  // cause 是结构化切换原因；detail 只保留日志所需的额外上下文，不参与状态判断。
  void SCANReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, FsmTransitionCause cause,
                                         const string &detail)
  {
    // 同一状态的重复调用只表示“再次请求/通知”，不打印，也不累计重试次数。
    //   guide/random 的初值策略由显式上下文标志决定，不能依赖这里。
    if (new_state == exec_state_)
      return;

    // 急停计时：只在真正进入/离开 EMERGENCY_STOP 时打点，用于兜底超时。
    if (new_state == EMERGENCY_STOP)
    {
      emergency_stop_since_ = node_->now();
      // 进入急停后原最终轨迹/等待上下文已失效：旧到达等待由下面的通用状态转换
      //   清理结束，不再保留。
    }
    else
    {
      emergency_stop_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
    }

    // 状态名表（下标对应枚举值，仅用于打印）
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    // 兜底中断后，新规划并进入 EXEC_TRAJ 才算完成“从当前位姿重新展开”。
    if (new_state == EXEC_TRAJ)
      fallback_stop_recovery_ = false;
    // 到达等待绑定进入时的期望状态：真实状态切换一旦离开该状态就整体结束。
    //   注意最终轨迹是在 GEN/REPLAN 里发布、随后才切到 EXEC；此时 expected_state
    //   已经是 EXEC，这次“进入 EXEC”不会误清刚创建的最终等待。
    if (arrival_wait_.kind != ArrivalWaitKind::NONE &&
        new_state != arrival_wait_.expected_state)
      endArrivalWait(detail.empty() ? "state_transition" : detail.c_str());
    if (new_state != EXEC_TRAJ)
      speed_replan_pending_ = false;
    // 真正切换进入 GEN_NEW_TRAJ 就是一轮新的局部轨迹生成；同状态重试不会走到这里。
    if (new_state == GEN_NEW_TRAJ)
      resetGuideAttemptForNewPlanningContext("state_enter_gen");
    RCLCPP_INFO(node_->get_logger(),
                "[fsm] event=state from=%s to=%s cause=%s detail=%s",
                state_str[pre_s].c_str(), state_str[int(new_state)].c_str(),
                fsmTransitionCauseName(cause),
                detail.empty() ? "-" : detail.c_str());
  }

  // 放弃当前任务：清目标、清轨迹、清控制器确认/等待，并让状态话题回到 idle。
  //   各失败出口（例如"失败太多"的急停退出、resume 失败等）都走这里。
  //   关键点：status_have_goal_ 必须一起清，否则 updatePlannerStatus 会一直报 running。
  void SCANReplanFSM::abandonMission(const char *reason)
  {
    // GOAL_REACHED 由控制器在最终目标附近主动锁存零输出；此时再发一条停车轨迹会清掉
    // controller 的到达锁存并让它重新执行轨迹，与"任务已经结束、机器人应保持停住"冲突。
    const bool controller_holds_stop = std::string(reason) == "GOAL_REACHED";
    if (stop_traj_on_finish_ && have_odom_ && !controller_holds_stop)
      callEmergencyStop(odom_pos_);
    // 若停车轨迹都分配失败，callEmergencyStop 已置 status_fatal_（进程内终态）。
    //   此时必须立刻停手：继续往下会发 failed 覆盖 error。FSM 的目标语义已无意义。
    if (status_fatal_)
    {
      have_target_ = false;
      have_new_target_ = false;
      trigger_ = false;
      status_have_goal_ = false;
      status_target_valid_ = false;
      status_is_stop_ = false;
      endArrivalWait("fatal");
      // 终态分支也要按"任务边界"清理，否则两套收尾会逐渐分叉
      resetReferenceTfStopState();
      clearResumeLatch();
      clearMissionGoalState();
      changeFSMExecState(WAIT_TARGET, FsmTransitionCause::Fatal, "FATAL");
      return;
    }

    have_target_ = false;
    have_new_target_ = false;
    trigger_ = false;
    need_hover_stop_ = false;
    fallback_stop_recovery_ = false;
    current_traj_is_final_segment_ = false;
    memory_error_latched_ = false;

    // 目标已清空：最终目标上下文与运行状态都必须失效
    status_have_goal_ = false;
    status_target_valid_ = false;
    status_is_stop_ = false;
    resetControllerArrival();
    status_problem_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
    // 【任务边界清理】任务已经结束：TF 停机状态、pause/门控缓存的目标与 world 快照
    //   都不能留着，否则下一次 pause→resume 会拿上一个任务的目标把机器人重新拉起来。
    resetReferenceTfStopState();
    clearResumeLatch();

    if (isWaypointSequenceMode())
    {
      active_waypoints_.clear();
      current_wp_ = 0;
    }

    // 唯一正常收尾 reason 是控制器确认后的 GOAL_REACHED。
    //   CLOSE_TO_GOAL / WAYPOINTS_DONE 不再自行结束任务；若旧路径意外走到这里，
    //   按任务失败收尾，避免绕过控制器确认。
    const bool normal_done = std::string(reason) == "GOAL_REACHED";
    changeFSMExecState(WAIT_TARGET,
                       normal_done ? FsmTransitionCause::GoalDone
                                   : FsmTransitionCause::FailureDone,
                       reason);

    // 【失败终止统一判定】各放弃出口（规划失败超限 / 急停退出 / resume 失败）
    //   都在这里收敛，不给调用点各打补丁，将来新增出口也不会漏。
    status_task_failed_ = !normal_done;
    if (status_task_failed_)
    {
      // 给一个与出口对应的具体原因（已由 setStatusReason 设过则不覆盖）
      if (status_reason_ == ReplanFailure::NONE)
      {
        if (std::string(reason) == "EMERGENCY_EXIT")
          setStatusReason(ReplanFailure::EMERGENCY_EXIT);
        else
          setStatusReason(ReplanFailure::MAX_REPLAN_FAIL);
      }
    }
    else if (!status_fatal_)
    {
      status_reason_ = ReplanFailure::NONE;
      status_reasons_.clear();
    }

    if (normal_done)
    {
      RCLCPP_INFO(node_->get_logger(), "[fsm] event=mission_done reason=%s rid=%llu",
                  reason, static_cast<unsigned long long>(replan_rid_));
    }
    else
    {
      RCLCPP_WARN(node_->get_logger(),
                  "[fsm] event=mission_failed reason=%s detail=%s rid=%llu",
                  reason, replanFailureToString(status_reason_),
                  static_cast<unsigned long long>(replan_rid_));
      // 【立即上报 failed】状态转移要求"立即上报"，不等下一拍。
      //   为什么不能只靠 updatePlannerStatus：本拍后续的检查（如新目标到达
      //   触发 armPlannerStatus）会清掉 status_task_failed_，导致这次失败被吞掉。
      //   发出去之后才清标记；随后任务清理完成，本函数末尾立即补发 idle。
      //   发不出去则保留标记，由下一拍 Failed 分支补发（成功后再补 idle）。
      if (status_task_failed_)
      {
        // 用 Safe 版：本函数可能从"内存紧张"的上下文进入（例如急停收尾），
        //   buildStatusJson 的字符串拼接在堆不足时会抛 bad_alloc。
        //   若在这里抛出去，异常会打穿定时器回调、让整个节点退出。
        if (publishPlannerStatusSafe("failed"))
          status_task_failed_ = false;
      }
    }

    clearMissionGoalState();
    // 让控制器立即看到"当前没有有效最终目标"；已到达的 controller 锁存会保持零输出。
    refreshFinalGoalContext();
    // 任务已经完成清理：goal_reached/failed 单发事件已经发出，这里立即补 idle。
    //   必须在所有回调之外、本回调返回之前发完，避免新目标回调抢在 idle 之前进入 running。
    publishIdleAfterSingleShot();
  }

  // 全局轨迹是否可用于规划：navi_mode=3 的 resume 必须等参考轨迹真正建好，
  // 否则 getLocalTarget 会在 duration<=0 时退化成"直奔远处终点"。
  bool SCANReplanFSM::hasUsableGlobalTraj() const
  {
    if (!planner_manager_)
      return false;
    return planner_manager_->global_data_.global_duration_ > 1e-3;
  }

  // 打印当前状态名（调试用）。
  void SCANReplanFSM::printFSMExecState()
  {
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};

    // 打印当前状态名（调试用）
    RCLCPP_DEBUG(node_->get_logger(), "[FSM] state: %s", state_str[int(exec_state_)].c_str());
  }

  // ==========================================================================
  // 【核心】execFSMCallback()：每 10 毫秒被调用一次，是状态机的主循环。
  //   1. 先处理“冻结”：如果底盘原地转向，就暂停轨迹时钟
  //   2. 每隔约 1 秒打印一次当前状态（方便观察）
  //   3. 用 switch 分派到六个状态中的一个，执行那个状态要做的事
  //   4. 收尾：finishProcess()，并发布调试数据
  // 下面每个 case 就是“某个状态下要做什么”。
  // ==========================================================================
  void SCANReplanFSM::execFSMCallback()
  {
    // 第一步：处理“冻结”（底盘原地转向时暂停轨迹时钟）
    updateLocalTrajTimeFreeze();
    // 同步运行状态（running/goal_reached/stopped）；放在最前，避免被后续的提前 return 跳过
    updatePlannerStatus();
    updateHealthSummary();
    // 【问题5修正】参考 TF 监控必须每拍都跑，包括门控（paused / disabled）期间。
    //   原来它排在两个门控 return 之后，于是门控期间 reference_tf_missing_since_
    //   不会被更新：等恢复时若 TF 已缺失很久，会立刻拿一个陈旧的时间戳判超时急停。
    //   这里只做"监控与记账"，不推进状态机；真正的状态迁移仍受门控约束。
    const bool reference_ok = monitorReferenceTransform();
    // 【进程内终态】进入 error 后不再推进状态机：语义是"必须重启节点"。
    //   继续规划在堆不可用时只会再次 bad_alloc；停车轨迹已在 enterFatalError
    //   之前由调用方（callEmergencyStop 失败路径）尽力发过一次。
    //   放在 updatePlannerStatus/monitorReferenceTransform 之后，保证状态仍持续上报。
    if (status_fatal_)
    {
      safety_stop_requested_ = false;
      safety_replan_requested_ = false;
      return;
    }
    // 外部停止（/mission/control = pause）：不重规划、不推进，直到 resume
    if (externally_stopped_)
    {
      safety_stop_requested_ = false;
      safety_replan_requested_ = false;
      return;
    }
    // 外部未使能：FSM 已下发静止轨迹，主循环冻结，不重规划
    if (!motion_enabled_)
    {
      safety_stop_requested_ = false;
      safety_replan_requested_ = false;
      return;
    }
    // 【V14】监控结果不能用来"冻结整个 FSM"：monitorReferenceTransform() 自己会在
    //   超宽限时切 EMERGENCY_STOP，而那个状态的 TF 恢复分支必须能继续跑到。
    (void)reference_ok;


    // 【到达统一收口】goal_reached 一旦发出（status_is_stop_），就结束本段任务。
    //   不能只在 EXEC_TRAJ 里消费：到达时 FSM 可能停在 GEN_NEW_TRAJ / REPLAN_TRAJ
    //   （例如到点后重规划一直失败），那样状态话题已经是 goal_reached → idle，
    //   而 FSM 还在继续重试，最后甚至会再报一个 failed（同一任务两种结局）。
    //   这里放在所有门控之后：暂停/未使能期间不结束任务。
    if (status_is_stop_)
    {
      RCLCPP_INFO(node_->get_logger(), "[fsm] event=task_arrived rid=%llu state=%s",
                  static_cast<unsigned long long>(replan_rid_),
                  exec_state_ == EXEC_TRAJ ? "EXEC_TRAJ" : "not_exec");
      abandonMission("GOAL_REACHED");
      return;
    }

    // 安全/兜底事件可能改变执行上下文；先结束已经不匹配当前状态/轨迹/目标的
    //   旧到达等待，避免旧等待影响安全处理或后续超时。
    ensureArrivalWaitContextValid("pre_safety");

    // 安全监控请求：50 ms 定时器里只检测、置标志，这里统一消费。
    //   重规划优先：EXEC 先切 REPLAN 给一次规划机会；GEN/REPLAN 已经在规划，
    //   只有进入急停窗口才停车；EMERGENCY 只清标志，不重规划。
    if (safety_replan_requested_ || safety_stop_requested_)
    {
      if (exec_state_ == WAIT_TARGET || exec_state_ == INIT)
      {
        safety_replan_requested_ = false;
        safety_stop_requested_ = false;
      }
      else
      {
        if (safety_replan_requested_)
        {
          safety_replan_requested_ = false;
          if (hasCloseToGoalWait())
          {
            // close wait 已是最终停车收尾：局部规划器在 <0.2m 内只会再次返回
            //   CLOSE_TO_GOAL。重规划没有意义，只保留安全停车路径；
            //   请求清掉，避免留到下一个任务误触发。
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "[fsm] event=safety_replan_ignored state=CLOSE_CONFIRM");
          }
          else if (exec_state_ == EXEC_TRAJ)
          {
            RCLCPP_WARN(node_->get_logger(),
                        "[fsm] event=safety_replan_request state=EXEC");
            // 新轨迹即将替换当前最终轨迹，旧最终到达尝试必须先结束。
            endArrivalWait("safety_replan");
            changeFSMExecState(REPLAN_TRAJ, FsmTransitionCause::InternalProgress, "SAFETY");
            return;
          }
        }
        if (safety_stop_requested_)
        {
          safety_stop_requested_ = false;
          if (exec_state_ != EMERGENCY_STOP)
          {
            RCLCPP_WARN(node_->get_logger(),
                        "[fsm] event=safety_stop_request state=%d",
                        static_cast<int>(exec_state_));
            setStatusReason(safety_stop_reason_);
            if (safety_stop_reason_ == ReplanFailure::EMERGENCY_TF_MISSING_COLLISION)
              reference_tf_stop_ = true;
            callEmergencyStop(odom_pos_);
            flag_escape_emergency_ = false;
            changeFSMExecState(EMERGENCY_STOP, FsmTransitionCause::SafetyEnter, "SAFETY");
            return;
          }
        }
      }
    }

    // 【resume 重建重试】resume 时没能重建出目标：任务仍在（running），
    //   主循环继续尝试重建，成功即接回任务。
    //   重建本身是参数/地图/TF 状态恢复问题，不应借用规划失败计数。
    if (resume_rebuild_pending_)
    {
      if (have_target_ && hasUsableGlobalTraj() && status_target_valid_)
      {
        resume_rebuild_pending_ = false;
        resume_rebuild_fails_ = 0;
      }
      else
      {
        if (resume_rebuild_fails_ >= kMaxResumeRebuildAttempts)
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "[fsm] event=resume_rebuild_exhausted rid=%llu fails=%d",
                       static_cast<unsigned long long>(replan_rid_), resume_rebuild_fails_);
          setStatusReason(ReplanFailure::GLOBAL_TRAJ_FAILED);
          abandonMission("RESUME_FAILED");
          return;
        }

        if (resumeAsArrivalIfAtGoal())
        {
          resume_rebuild_pending_ = false;
          resume_rebuild_fails_ = 0;
          status_reason_ = ReplanFailure::NONE;
          status_reasons_.clear();
          return;
        }
        if (rebuildTaskTarget())
        {
          const int tries = resume_rebuild_fails_;
          resume_rebuild_pending_ = false;
          resume_rebuild_fails_ = 0;
          status_reason_ = ReplanFailure::NONE;
          status_reasons_.clear();
          resetGuideAttemptForNewPlanningContext("resume_retry");
          changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::Resume, "RESUME_REBUILT");
          RCLCPP_INFO(node_->get_logger(),
                      "[fsm] event=resume_rebuilt rid=%llu retried=%d",
                      static_cast<unsigned long long>(replan_rid_), tries);
          return;
        }
        ++resume_rebuild_fails_;
        setStatusReason(ReplanFailure::GLOBAL_TRAJ_FAILED);
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                             "[fsm] event=resume_rebuild_retry rid=%llu fails=%d/%d",
                             static_cast<unsigned long long>(replan_rid_),
                             resume_rebuild_fails_, kMaxResumeRebuildAttempts);
        return;
      }
    }

    // 【延迟应用】暂停/冻结期间收到的新路径，若恢复时参考 TF 还不回来（mode3），
    //   当时只能退回 world 快照 / 锁存目标；等 TF 恢复后在这里补应用一次。
    //   全局规划器通常只在收到目标时发一次路径，错过这次，新目标就永久丢了。
    //   探测按 5Hz 节流（lookupTransformToWorld 内部另有 1s 的告警节流）。
    if (pending_path_ && navi_mode_ == NAVI_MODE::REFERENCE_PATH &&
        last_global_path_ && !last_global_path_->poses.empty() &&
        (node_->now() - last_pending_path_check_).seconds() >= kPendingPathCheckPeriod)
    {
      last_pending_path_check_ = node_->now();
      Eigen::Isometry3d world_from_path;
      if (lookupTransformToWorld(last_global_path_->header.frame_id, world_from_path))
      {
        RCLCPP_INFO(node_->get_logger(), "[fsm] event=pending_path_applied rid=%llu",
                    static_cast<unsigned long long>(replan_rid_));
        pathCallback(last_global_path_, /*is_resume=*/true);
        return;
      }
    }

    // 到达等待不再设置失败超时。这里只清理已经失效的等待上下文，避免它
    //   拦截后续状态分派；有效等待会一直保留，直到控制器确认或上下文切换。
    ensureArrivalWaitContextValid("pre_wait_dispatch");

    // CLOSE_TO_GOAL 后不清目标，只等控制器确认最终到达。
    //   等待只在它绑定于当前状态/目标/轨迹时阻塞状态机；有效性已在上面校验。
    //   updatePlannerStatus() 校验 GoalArrival 并发布 goal_reached 后，由上面的
    //   status_is_stop_ 分支收尾。
    if (hasCloseToGoalWait())
      return;

    // 下面几行：每 100 次（约 1 秒）打印一次当前状态
    static int fsm_num = 0;
    fsm_num++;
    // 每 100 次才打印一次
    if (fsm_num == 100)
    {
      // 打印状态；顺便提示是否还缺里程计 / 目标
      printFSMExecState();
      if (!have_odom_)
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000, "[fsm] event=no_odom");
      if (!trigger_)
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000, "[fsm] event=wait_goal");
      // 计数清零
      fsm_num = 0;
    }

    // FSM 自己检查后继缺失兜底：剩余轨迹已不足安全停车距离时直接急停。
    //   这是主循环内的同步检查，不新增独立 watchdog。
    if (maybeTriggerFallbackStop())
      return;

    // 第二步：按当前状态分派到不同分支
    switch (exec_state_)
    {
    // 状态 INIT：刚启动。等“有里程计”且“有目标触发”后，进入 WAIT_TARGET。
    // ---- 状态 INIT：等待“有里程计”且“有触发” ----
    case INIT:
    {
      // 还没收到里程计 → 继续等待
      if (!have_odom_)
      {
        return;
      }
      // 还没被触发 → 继续等待
      if (!trigger_)
      {
        return;
      }
      // 两个条件都满足 → 进入 WAIT_TARGET
      changeFSMExecState(WAIT_TARGET, FsmTransitionCause::Startup, "FSM");
      break;
    }

    // 状态 WAIT_TARGET：等待目标点。一旦有目标，就进入 GEN_NEW_TRAJ。
    // ---- 状态 WAIT_TARGET：等待目标点 ----
    case WAIT_TARGET:
    {
      // 还没有目标 → 什么都不做
      if (!have_target_)
        return;
      else
      {
        // 有目标了 → 去生成新轨迹
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::TargetStart, "FSM");
      }
      break;
    }

    // 状态 GEN_NEW_TRAJ：生成一条全新轨迹。
    // 先决定起点用哪个数据，再调用 callReboundReplan() 让总管规划。
    // 成功 → EXEC_TRAJ；失败 → 记录失败次数，等待重试。
    // ---- 状态 GEN_NEW_TRAJ：生成一条全新轨迹 ----
    case GEN_NEW_TRAJ:
    {
      // 先确定起点（默认里程计；有轨迹时用轨迹上的速度/加速度）
      setStartStateFromOdomOrCurrentTraj();

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      // 每条新的局部规划上下文只尝试一次 guide；guide 失败后的同上下文重试走 random。
      //   guide 是否已尝试只由显式标志决定，不再看同状态被调用了多少次。
      const ReplanInitMode init_mode = nextGenerationInitMode();

      // 交给规划总管规划，返回是否成功
      bool success = callReboundReplan(init_mode);
      // 成功 → 失败计数清零，进入“执行轨迹”状态
      if (success)
      {

        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, FsmTransitionCause::InternalProgress, "FSM");
        // 允许后续从急停中恢复
        flag_escape_emergency_ = true;
      }
      else
      // 失败 → 失败计数 +1，留在本状态下轮重试
      {
        // 已到局部目标：消费为到达，避免 GEN_NEW_TRAJ 自循环
        if (status_reason_ == ReplanFailure::CLOSE_TO_GOAL)
        {
          completeCurrentSegment("CLOSE_TO_GOAL");
          return;
        }
        if (!replanFailureIsBenign(status_reason_)) replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::InternalProgress, "FSM");
      }
      break;
    }

    // 状态 REPLAN_TRAJ：在已有轨迹基础上重新规划（例如偏离了、有障碍了）。
    // ---- 状态 REPLAN_TRAJ：重新规划 ----
    case REPLAN_TRAJ:
    {
      // 从当前轨迹出发重新规划。
      //   TF 跳变后的第一次：从实测里程计状态起算，避免用已失效的轨迹预测；
      //   候选顺序与 mode3 正常重规划一致，先 guide，失败后同轮尝试 random。
      bool success;
      if (navi_mode_ == NAVI_MODE::REFERENCE_PATH && tf_jump_replan_pending_)
      {
        tf_jump_replan_pending_ = false;
        setStartStateFromOdomActual();
        success = tryReplanCandidates(false);
      }
      else
      {
        success = planFromCurrentTraj();
      }
      if (success)
      {
        // 成功 → 进入执行状态
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, FsmTransitionCause::InternalProgress, "FSM");
      }
      else
      {
        // 已到局部目标：这是“到达”，不是失败，不能继续无限 REPLAN
        if (status_reason_ == ReplanFailure::CLOSE_TO_GOAL)
        {
          completeCurrentSegment("CLOSE_TO_GOAL");
          return;
        }
        // 失败 → 计数 +1，保持重规划状态继续尝试
        if (!replanFailureIsBenign(status_reason_)) replan_fail_count_++;
        changeFSMExecState(REPLAN_TRAJ, FsmTransitionCause::InternalProgress, "FSM");
      }

      break;
    }

    // 状态 EXEC_TRAJ：正在沿轨迹执行。
    // 计算“已经走了多久 t_cur”，取出当前位置；
    // 判断是否快到终点、是否该前往下一个航点、是否需要重新规划。
    // ---- 状态 EXEC_TRAJ：正在沿轨迹执行 ----
    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      // 取出当前局部轨迹数据
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = node_->now();
      // 已经执行了多少秒
      double t_cur = (time_now - info->start_time_).seconds();
      // 把时间夹在 [0, 总时长] 之内
      t_cur = min(info->duration_, t_cur);

      // 当前时刻应该到达的位置
      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      // 速度上限变化后，在当前执行状态下触发一次重规划，让轨迹按新上限生成。
      if (speed_replan_pending_)
      {
        speed_replan_pending_ = false;
        changeFSMExecState(REPLAN_TRAJ, FsmTransitionCause::InternalProgress, "SPEED_LIMIT");
        return;
      }

      // 【航点模式】已到当前航点附近（0.5 米内）→ 前往下一个航点
      if (isWaypointSequenceMode() &&
          current_wp_ + 1 < (int)active_waypoints_.size() &&
          (end_pt_ - odom_pos_).norm() < 0.5)
      {
        // 【V24】先规划成功再推进下标：否则规划失败也会前进，
        //   下一个航点被静默跳过，最终"成功到达"却漏走了若干航点。
        const int next_wp = current_wp_ + 1;
        current_wp_ = next_wp;
        if (planNextWaypoint())
        {
          changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::InternalProgress, "FSM");
          return;
        }
        // 规划失败 → 回退下标，留在本航点重试（计入失败次数）
        current_wp_ = next_wp - 1;
        if (!replanFailureIsBenign(status_reason_)) replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::InternalProgress, "FSM");
        return;
      }

      // 航点模式：轨迹走完 → 只推进到下一个中间航点。
      //   最后一个航点不再用时间/距离自行结束：它同样必须等控制器的 GoalArrival 确认，
      //   与 mode1/3 共用唯一的任务到点出口。
      const bool time_done = t_cur > info->duration_ - 1e-2;
      if (isWaypointSequenceMode() && time_done &&
          current_wp_ + 1 < (int)active_waypoints_.size())
      {
        const int next_wp = current_wp_ + 1;
        current_wp_ = next_wp;
        if (planNextWaypoint())
        {
          changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::InternalProgress, "FSM");
          return;
        }
        current_wp_ = next_wp - 1;
        if (!replanFailureIsBenign(status_reason_)) replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::InternalProgress, "FSM");
        return;
      }

      // 离终点已经很近 → 不必重规划，继续走完
      if ((end_pt_ - odom_pos_).norm() < no_replan_thresh_)
      {
        return;
      }
      // 离这条轨迹的起点很近 → 说明刚重规划过，也先不重规划
      else if ((info->start_pos_ - pos).norm() < replan_thresh_)
      {
        return;
      }
      // 其它情况 → 该重新规划了
      else
      {
        changeFSMExecState(REPLAN_TRAJ, FsmTransitionCause::InternalProgress, "FSM");
      }
      break;
    }

    // 状态 EMERGENCY_STOP：紧急停止。
    // 先把轨迹收缩成原地停住，然后等速度降下来再尝试恢复（如果开了 fail_safe）。
    // ---- 状态 EMERGENCY_STOP：紧急停止 ----
    case EMERGENCY_STOP:
    {
      // 急停兜底：避免 fail_safe=false / TF 跳变失败时任务永久停在 running+problem。
      //   只有已经停稳才收尾；没收住时继续等控制器/底盘把速度降下来。
      const double emergency_elapsed =
          emergency_stop_since_.nanoseconds() == 0
              ? 0.0
              : (node_->now() - emergency_stop_since_).seconds();
      const bool emergency_expired =
          emergency_stop_timeout_ > 0.0 && emergency_elapsed > emergency_stop_timeout_;
      if (reference_tf_stop_)
      {
        // 【V15】恢复前提是"TF 真的回来了"：
        //   用 monitorReferenceTransform() 本 tick 已查询并缓存的结果，
        //   **不要**在这里再调一次 lookupTransform —— 单线程执行器下
        //   重复查询会挤占 /tf 订阅回调的时间片，实测会让 TF 消息处理滞后，
        //   反而"永远等不到 TF 恢复"。
        const bool tf_ok = reference_tf_available_;

        // 注意：本分支**故意**不看 enable_fail_safe_，与下面普通急停分支不同。
        //   两者性质不一样：
        //     · 碰撞类急停 —— 障碍可能持续存在，自动恢复会导致"恢复→再撞"的
        //       震荡，所以必须由 enable_fail_safe_ 明确授权；
        //     · TF 停机   —— 是外部定位系统故障，故障解除即应恢复，
        //       此时继续停在原地没有安全收益，所以无条件恢复。

        // 坡道上速度可能长期降不到 0.1（定位微漂）→ TF 可用时不再等速度归零
        const bool tf_stop_timeout =
            reference_tf_stop_since_.nanoseconds() != 0 &&
            (node_->now() - reference_tf_stop_since_).seconds() > reference_tf_grace_;
        const bool physically_stopped = odom_vel_.norm() < 0.1;
        const bool stopped = physically_stopped || tf_stop_timeout;

        // TF 恢复（含此前因 TF 缺失/超时进入的急停）：可用且停稳即恢复规划。
        if (tf_ok && stopped)
        {
          reference_tf_stop_ = false;
          reference_tf_stop_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
          have_new_target_ = true;
          // 故障已解除：立即恢复规划
          changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::SafetyRecover, "TF_RECOVERED");
        }
        else if (emergency_expired && stopped)
        {
          // TF 长时间不回来，或跳变后重规划失败且没有新路径：任务无法继续。
          //   按 EMERGENCY_EXIT 统一收尾（failed），不让状态无限 running。
          RCLCPP_ERROR(node_->get_logger(),
                       "[fsm] event=emergency_timeout cause=tf_stop elapsed=%.1fs "
                       "tf_ok=%d",
                       emergency_elapsed, static_cast<int>(tf_ok));
          setStatusReason(ReplanFailure::EMERGENCY_EXIT);
          abandonMission("EMERGENCY_EXIT");
          return;
        }
        break;
      }

      // 刚进入急停：先把轨迹收缩成“停在原地”（只做一次）
      if (!emitEmergencyStopIfPending())
      {
        // 【V6】fail_safe=false 也必须有出口：否则 EMERGENCY_STOP 会永久停住，
        //   只能重启节点。这里改成"失败太多 → 放弃任务"，其它情况仍需 fail_safe。
        if (need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "Exiting EMERGENCY_STOP; switching to WAIT_TARGET for a new target");
          abandonMission("EMERGENCY_EXIT");
          return;
        }
        // 普通情况 → 回到 GEN_NEW_TRAJ 重新尝试规划。
        //   兜底截止点触发的急停停稳后必须重试规划，不能被 fail_safe=false 直接判失败；
        //   碰撞/TF 等原有急停仍遵守 fail_safe。
        const bool fallback_retry = fallback_stop_recovery_;
        if ((enable_fail_safe_ || fallback_retry) && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::SafetyRecover, "FSM");
        else if (emergency_expired && odom_vel_.norm() < 0.1)
        {
          // fail_safe=false，或规划器长期无法自恢复：到时间后按失败收尾，
          //   避免任务永远停在 running + problem=true。
          RCLCPP_ERROR(node_->get_logger(),
                       "[fsm] event=emergency_timeout cause=no_recovery elapsed=%.1fs",
                       emergency_elapsed);
          setStatusReason(ReplanFailure::EMERGENCY_EXIT);
          abandonMission("EMERGENCY_EXIT");
          return;
        }
      }

      // 本轮处理完成，清掉“刚进入急停”的标志
      flag_escape_emergency_ = false;
      break;
    }
    }

    // 第三步：收尾（失败太多则强制急停）
    finishProcess();

    // 第四步：发布调试数据（带当前时间戳）
    data_disp_.header.stamp = node_->now();
    data_disp_pub_->publish(data_disp_);
  }

  // 每轮主循环结束后的收尾：连续规划失败次数达到上限就进入急停。
  // 当前段已经到达局部目标：按航点模式推进，或结束本段
  void SCANReplanFSM::completeCurrentSegment(const char *reason)
  {
    if (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size())
    {
      // 【V24】先规划成功再推进下标
      const int next_wp = current_wp_ + 1;
      current_wp_ = next_wp;
      if (planNextWaypoint())
      {
        changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::InternalProgress, "NEXT_WAYPOINT");
        return;
      }
      current_wp_ = next_wp - 1;
      if (!replanFailureIsBenign(status_reason_)) replan_fail_count_++;
      changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::InternalProgress, "NEXT_WAYPOINT_FAIL");
      return;
    }

    // CLOSE_TO_GOAL 的语义是"起点与局部目标的 XY 平面距离 <0.10 m"。
    //   在 mode1/3 中，局部目标可能只是前方 horizon 截断点；只有"局部目标就是
    //   任务最终目标（local_target_is_traj_end_）且已进入最终目标范围"时，
    //   才进入等待控制器确认；否则是局部目标退化，回到重规划。
    //   最终是否到达不由 FSM 检查 odom，而是等 controller 的 GoalArrival。
    const bool close_to_goal_case = (std::string(reason) == "CLOSE_TO_GOAL");
    const bool final_close = close_to_goal_case && status_target_valid_ &&
                             local_target_is_traj_end_ && isFinalTaskGoalActive();
    if (close_to_goal_case && !final_close)
    {
      ++replan_fail_count_;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[fsm] event=close_to_goal_degenerate rid=%llu local_end=%d "
                           "final_scope=%d",
                           static_cast<unsigned long long>(replan_rid_),
                           static_cast<int>(local_target_is_traj_end_),
                           static_cast<int>(isFinalTaskGoalActive()));
      changeFSMExecState(GEN_NEW_TRAJ, FsmTransitionCause::InternalProgress, "CLOSE_TO_GOAL_DEGENERATE");
      return;
    }
    if (final_close)
    {
      if (hasCloseToGoalWait())
        return;
      // 目标上下文会由 updatePlannerStatus() 的 refreshFinalGoalContext() 在本拍/
      // 下一拍发出；这里只进入"等确认"状态，不发送原地停车轨迹：静止占位
      // 曲线没有空间前进量，不能充当最终接近路径。
      beginCloseToGoalWait("complete_current_segment");
      RCLCPP_INFO(node_->get_logger(),
                  "[fsm] event=close_to_goal_wait_confirm rid=%llu goal_id=%llu "
                  "dist=%.2fm",
                  static_cast<unsigned long long>(replan_rid_),
                  static_cast<unsigned long long>(goal_context_seq_),
                  (mission_goal_pt_ - odom_pos_).norm());
      return;
    }

    abandonMission(reason);
  }

  void SCANReplanFSM::finishProcess()
  {
    // 重规划期间出现 std::bad_alloc：进程状态已不可信，直接转入急停。
    if (memory_error_latched_)
    {
      memory_error_latched_ = false;
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      setStatusReason(ReplanFailure::MEMORY_ERROR);
      changeFSMExecState(EMERGENCY_STOP, FsmTransitionCause::SafetyEnter, "MEMORY_ERROR");
      return;
    }

    // 连续规划失败达到 max_replan_fail_count_（原始仓库为 1000）：进入急停。
    if (replan_fail_count_ >= max_replan_fail_count_)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Replan failed %d times; emergency stop and wait for a new target",
                  replan_fail_count_);
      replan_fail_count_ = 0;
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      setStatusReason(ReplanFailure::MAX_REPLAN_FAIL);
      changeFSMExecState(EMERGENCY_STOP, FsmTransitionCause::SafetyEnter, "finishProcess");
    }
  }

  // 进入进程内终态 error。
  //   只在**确定性证据**成立时调用：连最小分配（停车轨迹）都失败，
  //   说明堆已无可用块，继续规划只会再次失败。
  //   进入后恒报 error，不再自动清除（节点重启后内存重建 ⇒ 自然回 idle）。
  void SCANReplanFSM::enterFatalError(const char *reason)
  {
    if (status_fatal_)
      return;
    status_fatal_ = true;
    status_fatal_since_ = node_->now();
    // 【内存安全】本函数只会从 bad_alloc 的 catch 里被调用，因此每一步都可能再次抛出。
    //   最危险的两条分配路径已经排除：原因表在 init() 里 reserve 过（push_back 不扩容），
    //   状态发布走 publishPlannerStatusSafe()。剩下只有日志格式化，包在 try 里：
    //   日志写不出来也不影响"终态已置位"这个事实，下一拍仍会尝试上报 error。
    status_reason_ = ReplanFailure::MEMORY_ERROR;
    try
    {
      if (std::find(status_reasons_.begin(), status_reasons_.end(),
                    ReplanFailure::MEMORY_ERROR) == status_reasons_.end())
        status_reasons_.push_back(ReplanFailure::MEMORY_ERROR);
      RCLCPP_ERROR(node_->get_logger(),
                   "[fsm] event=fatal reason=%s rid=%llu detail=memory_unavailable "
                   "action=restart_node",
                   reason, static_cast<unsigned long long>(replan_rid_));
    }
    catch (const std::bad_alloc &)
    {
      // 堆已不可用：连日志都放弃，状态标志已经置位，语义不受影响
    }
    // 立即上报 error（状态转移要求立即上报，不等下一拍）
    publishPlannerStatusSafe("error");
  }

  // 从当前位置重新规划：
  //   mode3 的起点状态直接来自当前 odom；
  //   其它模式保留历史行为（位置 odom、速度/加速度尽量沿用旧轨迹）。
  // 这是最常见的重规划方式（比如检测到障碍时）。
  bool SCANReplanFSM::planFromCurrentTraj()
  {
    // 取出当前局部轨迹数据
    LocalTrajData *info = &planner_manager_->local_data_;
    rclcpp::Time time_now = node_->now();
    // 这条轨迹已经执行了多少秒
    double t_cur = (time_now - info->start_time_).seconds();
    // 把时间夹在 [0, 总时长] 之内（防止负值或超界）
    t_cur = std::min(std::max(t_cur, 0.0), info->duration_);

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

    // 参考路径模式下，所有局部规划的起点 x/y 与速度取当前真机 odom 状态；
    //   z 在 getLocalTarget() 中取参考高度。不再用旧局部轨迹预测，
    //   也不再依赖是否处于恢复路径。
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      setStartStateFromOdomActual();

      // 【原始策略】每次 mode3 REPLAN 前先检查任务终点；末端被占则沿轨迹回退，
      //   直接改 end_pt_；不再在这里做目标附近降级。
      if (!adjustGlobalTargetIfOccupied())
      {
        setStatusReason(ReplanFailure::TARGET_OCCUPIED);
        return false;
      }
      // mode3 只使用 guide → random，禁用 reuse。
      if (!tryReplanCandidates(false))
        return false;

      return true;
    }

    // 起点 = 机器人当前位置
    start_pt_ = odom_pos_;
    // 速度、加速度都从“当前轨迹”上取，保证重规划后轨迹平滑衔接
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    // 计算“从当前位置指向目标”的水平方向
    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    // 如果当前速度是朝反方向走的（背对目标）
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      // 就把速度、加速度清零，避免越走越远
      start_vel_.setZero();
      start_acc_.setZero();
    }

    // 重新生成一条“从当前位置到终点”的全局参考轨迹
    // 若目标此前被判为"不可达、轨迹已截断"，则重建到那个可达点，
    // 避免每轮都把轨迹重新拉回真实目标（障碍处）→ 重复截断。
    const Eigen::Vector3d replan_end_pt = end_pt_;
    if (!planner_manager_->planGlobalTraj(
            start_pt_,
            start_vel_,
            start_acc_,
            replan_end_pt,
            Eigen::Vector3d::Zero(),
            Eigen::Vector3d::Zero()))
    {
      // 失败 → 打错误日志并返回
      RCLCPP_ERROR(node_->get_logger(),
                   "[navi_mode=%d] Unable to refresh global trajectory from odom to current target", navi_mode_);
      setStatusReason(ReplanFailure::GLOBAL_TRAJ_FAILED);
      return false;
    }

    // 检查终点是否落在障碍里（若在，会沿轨迹回退找一个能站的点）
    if (!adjustGlobalTargetIfOccupied())
    {
      setStatusReason(ReplanFailure::TARGET_OCCUPIED);
      return false;
    }

    // 候选顺序：同一目标下先 reuse（若可用），再 guide，最后 random。
    // reuse 不可用时直接跳过；random 只有前两个候选都失败才会执行。
    if (!tryReplanCandidates(reuseCandidateAvailable()))
      return false;

    // 规划成功
    return true;
  }

  // mode3 所有局部规划的统一起点状态。
  //   x/y 取真机 odom；z 在 getLocalTarget() 中会换成参考轨迹高度。
  void SCANReplanFSM::setStartStateFromOdomActual()
  {
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_ = odom_acc_;
    // 地面底盘的实际高度主要由地面/底盘决定，控制器也不下发 z 向速度。
    //   把 /lio 的 z 向速度和加速度原样作为 B 样条边界约束，会让重规划轨迹
    //   在起步阶段跟着 LIO 的向下抖动先下探再回参考高度。
    //   z 位置随后由 getLocalTarget() 接到参考高度，z 向边界导数保持为 0。
    start_vel_.z() = 0.0;
    start_acc_.z() = 0.0;
  }

  // 起点 footprint 严格检查：用当前 odom 位置、当前 odom yaw 与当前膨胀地图。
  bool SCANReplanFSM::startFootprintValid() const
  {
    if (!have_odom_ || !planner_manager_ || !planner_manager_->grid_map_)
      return false;
    return planner_manager_->grid_map_->getInflateOccupancy(odom_pos_, getOdomYaw()) == 0;
  }

  // 决定“起点”用哪套数据：默认用里程计；
  // 如果当前已有轨迹且在时间范围内，就用轨迹上的速度/加速度，让衔接更平滑。
  void SCANReplanFSM::setStartStateFromOdomOrCurrentTraj()
  {
    // mode3：所有局部规划的起点 x/y 与速度取当前 odom；z 由 getLocalTarget()
    //   取参考高度。不再用旧局部轨迹的速度/加速度覆盖。
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      setStartStateFromOdomActual();
      return;
    }

    // 其它模式保留历史行为：位置 odom、速度 odom、加速度初始 0。
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    LocalTrajData *info = &planner_manager_->local_data_;
    // 如果当前没有正在执行的轨迹（还没开始过）→ 就用默认方案
    if (info->start_time_.seconds() < 1e-5 || info->duration_ <= 1e-5)
      return;

    // 当前时刻距离轨迹开始过了多久
    const double raw_t_cur = (node_->now() - info->start_time_).seconds();
    // 时间明显超出轨迹范围（或为负）→ 也用默认方案
    if (raw_t_cur < -1e-3 || raw_t_cur > info->duration_ + 0.2)
      return;

    // 把时间夹进有效范围
    const double t_cur = std::min(std::max(raw_t_cur, 0.0), info->duration_);
    // 用轨迹上的速度/加速度作为起点状态（比用里程计更平滑）
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    // 如果速度背对目标 → 清零，避免“往反方向起步”
    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }
  }

  // ==========================================================================
  // checkCollisionCallback()：每 50 毫秒被调用一次，负责“安全检查”。
  // 做法：沿着当前局部轨迹往前走，每隔 0.01 秒取一个点，问地图“这里能站人吗”。
  //   检查整条当前局部轨迹。
  //   发现会撞：只置“重规划/急停”请求，不在这里调用规划器；由主循环统一消费。
  // ==========================================================================
  void SCANReplanFSM::checkCollisionCallback()
  {
    // 【V21】不在这里再调 updateLocalTrajTimeFreeze()：
    //   它按"距上次调用"推进冻结/夹紧，两个定时器（10 ms / 50 ms）交替调用会让
    //   dt 的语义混乱（一半采样被顺延、一半没有）。时钟只由主循环统一维护。
    // 外部停止 / 未使能期间不做碰撞检查
    if (externally_stopped_ || !motion_enabled_)
      return;
    // 进程内终态（必须重启）：不再做碰撞检查，避免触发重规划。
    if (status_fatal_)
      return;

    // 取出当前局部轨迹和地图
    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    // 参考 TF 已判定异常并急停过 → 不再做碰撞检查
    if (reference_tf_stop_)
      return;
    // 只要还有一条已发布轨迹，就继续监控；WAIT_TARGET（无轨迹）除外。
    //   急停只在“已进入急停窗口”时请求停车，不触发重规划。
    if (exec_state_ == WAIT_TARGET || info->start_time_.seconds() < 1e-5)
      return;

    /* ---------- check trajectory ---------- */
    // 采样步长：每 0.01 秒取一个点
    constexpr double time_step = 0.01;
    // 这条轨迹已经执行了多久
    double t_cur = (node_->now() - info->start_time_).seconds();
    // 从当前时刻往后，逐步检查整条轨迹
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      // P17a：跳过起点附近，避免把机器人自身膨胀层判成碰撞
      if (collision_skip_from_start_ > 0.0 && t - t_cur < collision_skip_from_start_)
        continue;

      // 该时刻的位置
      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t);
      // 再取后面一点点位置，用两点连线方向估计机器人的朝向
      Eigen::Vector3d pos_next = info->position_traj_.evaluateDeBoorT(std::min(t + time_step, info->duration_));
      const double hit_yaw = estimateYawFromSegment(pos, pos_next);
      // 问地图：机器人以这个朝向待在这里，会不会撞？
      if (map->getInflateOccupancy(pos, hit_yaw))
      {
        const double body_pitch = map->getBodyPitch();
        const double body_roll = map->getBodyRoll();
        const double self_yaw = getOdomYaw();
        const double off = map->getDoubleCylinderOffset();
        const double cp = std::cos(body_pitch), sp = std::sin(body_pitch);
        const Eigen::Vector3d self_axis(cp * std::cos(self_yaw), cp * std::sin(self_yaw), sp);
        const Eigen::Vector3d hit_axis(cp * std::cos(hit_yaw), cp * std::sin(hit_yaw), sp);
        const Eigen::Vector3d self_front = odom_pos_ + off * self_axis;
        const Eigen::Vector3d self_rear = odom_pos_ - off * self_axis;
        const Eigen::Vector3d hit_front = pos + off * hit_axis;
        const Eigen::Vector3d hit_rear = pos - off * hit_axis;
        const int self_occ = map->getInflateOccupancy(odom_pos_, self_yaw);
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
                             "[collision] ahead=%.2fs pos=(%.2f,%.2f,%.2f) self_occ=%d "
                             "pitch=%.1fdeg roll=%.1fdeg yaw=%.1fdeg hit_yaw=%.1fdeg "
                             "self_front=(%.2f,%.2f,%.2f) self_rear=(%.2f,%.2f,%.2f) "
                             "hit_front=(%.2f,%.2f,%.2f) hit_rear=(%.2f,%.2f,%.2f) -> 先尝试重规划",
                             t - t_cur, pos(0), pos(1), pos(2), self_occ,
                             body_pitch * 180.0 / M_PI, body_roll * 180.0 / M_PI,
                             self_yaw * 180.0 / M_PI, hit_yaw * 180.0 / M_PI,
                             self_front(0), self_front(1), self_front(2),
                             self_rear(0), self_rear(1), self_rear(2),
                             hit_front(0), hit_front(1), hit_front(2),
                             hit_rear(0), hit_rear(1), hit_rear(2));
        // 参考 TF 缺失期间又检测到碰撞 → 请求急停（此时无法确认参考路径是否仍安全）
        if (navi_mode_ == NAVI_MODE::REFERENCE_PATH &&
            reference_tf_missing_since_.nanoseconds() != 0)
        {
          safety_stop_requested_ = true;
          safety_stop_reason_ = ReplanFailure::EMERGENCY_TF_MISSING_COLLISION;
          return;
        }

        const double ttc = t - t_cur;
        // close-to-goal 等待期间只接受安全停车，不接受安全重规划：
        //   机器人已在最终目标附近，局部规划只会再次返回 CLOSE_TO_GOAL；
        //   重规划请求直接丢弃，避免它残留到下一个任务。
        if (hasCloseToGoalWait())
        {
          safety_replan_requested_ = false;
          if (ttc < emergency_time_)
          {
            safety_stop_requested_ = true;
            safety_stop_reason_ = ReplanFailure::EMERGENCY_SAFETY;
          }
          return;
        }
        // 【快速验证 / local_planner 式】检测到碰撞立即在回调内尝试规划一次：
        //   成功 -> 直接 EXEC；失败且 ttc<emergency -> 立即发停车样条进急停；
        //   失败但还远 -> 进 REPLAN，由 10ms 主循环无退避地重试。
        if (reactive_mode_ && !reactive_plan_guard_ &&
            exec_state_ != EMERGENCY_STOP)
        {
          reactive_plan_guard_ = true;
          const bool ok = planFromCurrentTraj();
          reactive_plan_guard_ = false;
          safety_replan_requested_ = false;
          if (ok)
          {
            safety_stop_requested_ = false;
            changeFSMExecState(EXEC_TRAJ, FsmTransitionCause::InternalProgress, "SAFETY");
            return;
          }
          if (ttc < emergency_time_)
          {
            RCLCPP_WARN(node_->get_logger(),
                        "[fsm] reactive: immediate replan failed, emergency stop ahead=%.3fs",
                        ttc);
            callEmergencyStop(odom_pos_);
            flag_escape_emergency_ = false;
            changeFSMExecState(EMERGENCY_STOP, FsmTransitionCause::SafetyEnter, "SAFETY");
            return;
          }
          changeFSMExecState(REPLAN_TRAJ, FsmTransitionCause::InternalProgress, "SAFETY");
          return;
        }
        // 重规划优先：先置重规划请求；GEN/REPLAN 中已有规划在跑，不重复触发。
        safety_replan_requested_ = true;
        // 只有“已经在规划/已急停”且进入急停窗口时，才同时请求停车。
        // EXEC 由主循环转 REPLAN 再尝试一次规划；失败后下一拍再急停。
        if (exec_state_ != EXEC_TRAJ && ttc < emergency_time_)
        {
          safety_stop_requested_ = true;
          safety_stop_reason_ = ReplanFailure::EMERGENCY_SAFETY;
        }
        return;
      }
    }
  }

  // 起点“脱困”：把落在膨胀层里的重规划起点推到最近的自由格。
  //   为什么需要它：机器人自身位置（脚边点云 / 贴身墙面）常常就落在自己的膨胀层内，
  //   而“轨迹时钟跟随实际进度”之后，重规划起点 ≈ 机器人自身位置，于是
  //     A* 起点调整会一路退出搜索池（INIT_ERR）、优化器会以
  //     “First three control points are in obstacles” 失败 → 机器狗原地不动、时钟冻结 → 死锁。
  //   做法：沿“起点 → 局部目标”方向逐格前推，最多 start_escape_max_offset_ 米。
  bool SCANReplanFSM::pushStartPtOutOfInflation()
  {
    auto map = planner_manager_->grid_map_;
    if (!map)
      return false;

    const double yaw = getOdomYaw();
    // 起点本来就在自由格 → 什么都不用做
    if (map->getInflateOccupancy(start_pt_, yaw) == 0)
      return false;

    const double step = map->getResolution();
    const int step_max = std::max(1, static_cast<int>(std::ceil(start_escape_max_offset_ / step)));

    // 【CLOSE_TO_GOAL 自伤修复】推进起点时不能把起点送到局部目标附近：
    //   getLocalTarget 用 min_target_dist(0.30~0.40 m) 校验过距离，
    //   但 reboundReplan 的早退门槛是 XY 0.10 m。若这里把起点朝目标推 0.3~0.4 m，
    //   推完之后 XY 距离掉到 0.10 m 以下，规划器就会把自己刚通过校验的目标判成"已到达"。
    //   因此：任何候选点都必须与局部目标保持 > kMinGoalClearance 的距离。
    const double kMinGoalClearance =
        std::max(0.25, 1.25 * planner_manager_->pp_.ctrl_pt_dist);
    const Eigen::Vector2d goal_xy = local_target_pt_.head<2>();
    auto keepsGoalDistance = [&](const Eigen::Vector3d &cand) {
      // 局部目标就是轨迹末端时不做这个限制：此时靠近是"合法到达"，
      // 与 targetFarEnough 的 t>=duration 豁免保持一致。
      if (local_target_is_traj_end_)
        return true;
      return (cand.head<2>() - goal_xy).norm() > kMinGoalClearance;
    };

    // 【V20】多方向脱困，与 A* 的起点脱困保持一致。
    //   原来只沿"起点→局部目标"单向推进：目标在身后时会把起点推得更深。
    //   顺序：朝局部目标 → 朝反方向 → 绕起点 8 方向。
    Eigen::Vector2d primary = local_target_pt_.head<2>() - start_pt_.head<2>();
    if (primary.norm() < 1e-3)
      primary = Eigen::Vector2d(std::cos(yaw), std::sin(yaw));
    primary.normalize();

    auto try_direction = [&](const Eigen::Vector2d &dir) -> bool {
      for (int k = 1; k <= step_max; ++k)
      {
        Eigen::Vector3d cand = start_pt_;
        cand.head<2>() += dir * (step * k);
        if (map->getInflateOccupancy(cand, yaw) != 0)
          continue;
        // 推完之后不能贴到局部目标上，否则 reboundReplan 会判 CLOSE_TO_GOAL
        if (!keepsGoalDistance(cand))
          break;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[replan] start point was inside an inflated cell; pushed by %.2f m "
                             "(dir=%.2f,%.2f)",
                             step * k, dir(0), dir(1));
        start_pt_ = cand;
        return true;
      }
      return false;
    };

    if (try_direction(primary))
      return true;
    if (try_direction(-primary))
      return true;
    for (int a = 0; a < 8; ++a)
    {
      const double ang = a * M_PI / 4.0;
      const Eigen::Vector2d dir(std::cos(ang), std::sin(ang));
      if (try_direction(dir))
        return true;
    }

    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                         "[replan] no free start point within %.2f m; keep the original start",
                         start_escape_max_offset_);
    return false;
  }


  // 调用规划总管做一次规划（先取局部目标点，再交给总管）。
  // 成功后把算出的轨迹打包成 Bspline 消息发布出去。
  // init_mode 明确指定本次初始路径候选来源。
  bool SCANReplanFSM::callReboundReplan(ReplanInitMode init_mode)
  {
    // 已经确认内存状态不可信：本轮不再尝试分配，交由 finishProcess() 转急停。
    if (memory_error_latched_)
      return false;
    const auto plan_t0 = std::chrono::steady_clock::now();
    try
    {
      return callReboundReplanImpl(init_mode);
    }
    catch (const std::bad_alloc &)
    {
      const double plan_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - plan_t0).count();
      handleReplanMemoryError(plan_ms);
      return false;
    }
  }

  bool SCANReplanFSM::reuseCandidateAvailable()
  {
    if (!planner_manager_ || have_new_target_)
      return false;
    // 控制器已经判定旧局部轨迹不可信、正在等恢复轨迹时必须从当前位置
    // 重新展开；不能把旧轨迹的剩余段再接进恢复轨迹。
    if (fallback_stop_recovery_)
      return false;
    if (!planner_manager_->pp_.reuse_previous_traj_)
      return false;
    const auto &info = planner_manager_->local_data_;
    if (info.traj_id_ <= 0)
      return false;
    const double t_cur = (node_->now() - info.start_time_).seconds();
    return scan_planner::canReusePreviousTrajectory(t_cur, info.duration_);
  }

  bool SCANReplanFSM::tryReplanCandidates(bool allow_reuse)
  {
    for (const ReplanInitMode mode : replanCandidateOrder(allow_reuse))
      if (callReboundReplan(mode))
        return true;
    return false;
  }

  void SCANReplanFSM::handleReplanMemoryError(double plan_ms)
  {
    memory_error_latched_ = true;
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                          "[fsm] event=memory_error rid=%llu traj_id=%d reason=bad_alloc "
                          "action=emergency_stop plan_ms=%.1f",
                          static_cast<unsigned long long>(replan_rid_),
                          planner_manager_ ? planner_manager_->local_data_.traj_id_ : -1,
                          plan_ms);
    setStatusReason(ReplanFailure::MEMORY_ERROR);
    recordReplanResult(false, ReplanFailure::MEMORY_ERROR, plan_ms);
    // 当前线程已经无法安全继续本轮规划：只置位，由 finishProcess() 统一切急停。
    // 不在这里 changeFSMExecState()，否则调用方会紧接着把状态改回 GEN_NEW_TRAJ/REPLAN_TRAJ。
    need_hover_stop_ = true;
    flag_escape_emergency_ = true;
  }

  bool SCANReplanFSM::callReboundReplanImpl(ReplanInitMode init_mode)
  {
    const auto plan_t0 = std::chrono::steady_clock::now();
    auto plan_ms = [&]() {
      return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - plan_t0).count();
    };
    ReplanFailure finish_reason = ReplanFailure::NONE;
    // 每次重规划一个唯一 rid：A*/优化/可行性/失败汇总都用它串起来
    ++replan_rid_;
    if (planner_manager_) planner_manager_->setDiagContext(replan_rid_, diag_verbose_);

    auto log_replan_failure = [this](ReplanFailure reason) {
      const ReplanFailure r = (reason == ReplanFailure::NONE) ? ReplanFailure::UNKNOWN : reason;
      if (replanFailureIsBenign(r)) return;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "[fsm] event=replan_failed rid=%llu traj_id=%d reason=%s replan_fail=%d/%d",
                           static_cast<unsigned long long>(replan_rid_),
                           planner_manager_ ? planner_manager_->local_data_.traj_id_ : -1,
                           replanFailureToString(r), replan_fail_count_, max_replan_fail_count_);
    };
    // 【原始策略】不再在每次重规划里做目标附近降级；任务终点被占由
    //   adjustGlobalTargetIfOccupied() 沿全局轨迹回退并改 end_pt_。
    //   getLocalTarget() 的局部目标 fallback 走原始内联前后搜索。

    // 第一步：从全局轨迹上取“前方 planning_horizon 处”的点作为局部目标；
    // 参考路径模式下若拿不到参考系变换会返回 false，本轮规划直接放弃
    if (!getLocalTarget())
    {
      setStatusReason(last_target_failure_);
      log_replan_failure(last_target_failure_);
      recordReplanResult(false, last_target_failure_, plan_ms());
      return false;
    }

    // 第二步：mode3 严格检查当前 odom 起点的 footprint；
    //   起点不可用就按规划失败处理，绝不把规划起点挪到参考路径或附近自由格。
    //   mode1/2 仍保留历史的起点脱困行为。
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      if (!startFootprintValid())
      {
        const ReplanFailure reason = ReplanFailure::START_IN_OBSTACLE;
        setStatusReason(reason);
        log_replan_failure(reason);
        recordReplanResult(false, reason, plan_ms());
        return false;
      }
    }
    else
    {
      pushStartPtOutOfInflation();
    }

    // 第二步：让规划总管真正规划一条局部轨迹
    bool plan_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_,
                                        init_mode, fallback_stop_recovery_);

    // 明确禁止“本地全局兜底”：局部规划失败时不得用“当前位置 → 终点”的直线
    // 覆盖 global_data_。mode3 的外部 /global_path 始终是唯一权威全局参考；
    // 失败按正常规划重试处理，不再在这里改写全局轨迹。
    if (!plan_success)
    {
      const ReplanFailure reason = planner_manager_->lastFailureReason();
      finish_reason = reason;
      setStatusReason((reason == ReplanFailure::NONE) ? ReplanFailure::UNKNOWN : reason);
      log_replan_failure(reason);
    }
    // “新目标”标志用完即清（它只影响第一次规划）
    have_new_target_ = false;

    if (plan_success)
    {
      // 新轨迹已经生成：清掉旧轨迹上的安全请求，避免刚避完又因旧请求急停。
      safety_stop_requested_ = false;
      safety_replan_requested_ = false;
      speed_replan_pending_ = false;
    }

    // 打印规划结果（ROS 日志，带 rid）
    const auto fail_reason = planner_manager_ ? planner_manager_->lastFailureReason() : ReplanFailure::NONE;
    RCLCPP_DEBUG(node_->get_logger(),
                "[diag] rid=%llu stage=fsm event=replan ok=%d reason=%s traj_id=%d",
                static_cast<unsigned long long>(replan_rid_), static_cast<int>(plan_success),
                replanFailureToString(fail_reason), planner_manager_ ? planner_manager_->local_data_.traj_id_ : -1);

    // ---- 【P9 诊断】每次重规划的几何量（只打印，不改行为）----
    //   看两个数：bearing=局部目标相对机身朝向的夹角（±180° = 目标在身后 → 控制器会原地调头）；
    //             d_target=局部目标距离（≈0 说明局部目标退化了 → 轨迹方向没有意义）。
    {
      const double yaw = getOdomYaw();
      const Eigen::Vector2d to_tgt = local_target_pt_.head<2>() - odom_pos_.head<2>();
      const double d_tgt = to_tgt.norm();
      double bearing_deg = 0.0;
      if (d_tgt > 1e-3)
      {
        const double raw = std::atan2(to_tgt(1), to_tgt(0)) - yaw;
        bearing_deg = std::atan2(std::sin(raw), std::cos(raw)) * 180.0 / M_PI;
      }
      Eigen::Vector2d tdir(0.0, 0.0);
      double traj_dur = 0.0;
      if (plan_success)
      {
        const auto &info = planner_manager_->local_data_;
        traj_dur = info.duration_;
        if (traj_dur > 1e-3)
        {
          const Eigen::Vector3d p0 = info.position_traj_.evaluateDeBoorT(0.0);
          const Eigen::Vector3d p1 = info.position_traj_.evaluateDeBoorT(std::min(0.1, traj_dur));
          tdir = (p1 - p0).head<2>();
          if (tdir.norm() > 1e-6)
            tdir.normalize();
        }
      }
      // 同一时刻的 z 轴快照（info 级低频）：连续多拍看走势即可判断
      //   是"上游给的目标 z 就不对"还是"局部目标被抬高"。
      {
        const double dz_in = local_target_pt_(2) - start_pt_(2);
        if (std::abs(dz_in) > kLocalTargetZJump)
        {
          RCLCPP_WARN(node_->get_logger(),
                      "[fsm] event=replan_z_jump rid=%llu ok=%d start_z=%.2f target_z=%.2f "
                      "dz=%.2f robot_z=%.2f goal_z=%.2f traj_end_flag=%d",
                      static_cast<unsigned long long>(replan_rid_),
                      static_cast<int>(plan_success), start_pt_(2), local_target_pt_(2),
                      dz_in, odom_pos_(2), end_pt_(2),
                      static_cast<int>(local_target_is_traj_end_));
        }
        else
        {
          RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                               "[fsm] event=replan_z rid=%llu ok=%d start_z=%.2f target_z=%.2f "
                               "dz=%.2f robot_z=%.2f goal_z=%.2f traj_end_flag=%d",
                               static_cast<unsigned long long>(replan_rid_),
                               static_cast<int>(plan_success), start_pt_(2), local_target_pt_(2),
                               dz_in, odom_pos_(2), end_pt_(2),
                               static_cast<int>(local_target_is_traj_end_));
        }
      }

      RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), diag_throttle_ms_,
                           "[replan-geom] rid=%llu ok=%d robot=(%.2f,%.2f,yaw=%.0f) goal=(%.2f,%.2f) d_goal=%.2f "
                           "start=(%.2f,%.2f) target=(%.2f,%.2f) d_target=%.2f bearing=%.0fdeg "
                           "traj_dir=(%.2f,%.2f) traj_dur=%.2f",
                           static_cast<unsigned long long>(replan_rid_), static_cast<int>(plan_success), odom_pos_(0), odom_pos_(1), yaw * 180.0 / M_PI,
                           end_pt_(0), end_pt_(1), (end_pt_ - odom_pos_).norm(),
                           start_pt_(0), start_pt_(1), local_target_pt_(0), local_target_pt_(1),
                           d_tgt, bearing_deg, tdir(0), tdir(1), traj_dur);
    }

    // ---- 成功：把轨迹打包成消息发布出去 ----
    if (plan_success)
    {
      if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      {
        last_reference_to_world_ = planning_reference_to_world_;
        have_last_reference_transform_ = true;
      }

      // 取出刚算好的局部轨迹
      auto info = &planner_manager_->local_data_;

      // 最终段标记必须在打包消息前确定：只有任务最终目标范围内的最终段
      //   才带 final_segment=true，控制器据此等待该轨迹执行完成后再确认到达。
      //   mode2 中间航点仍由 FSM 推进，不是最终段。
      const bool final_plan =
          local_target_is_traj_end_ && isFinalTaskGoalActive();

      /* publish traj */
      // 构造要发送的 B 样条消息
      scan_planner_msgs::msg::Bspline bspline;
      // 阶数固定为 3（三次 B 样条，与规划器内部一致）
      bspline.order = 3;
      // 起始时刻 + 轨迹编号（控制器靠它们判断是不是新轨迹）
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;
      bspline.goal_id = goal_context_seq_;
      bspline.final_segment = final_plan;
      current_traj_is_final_segment_ = final_plan;

      // 把控制点从矩阵搬进消息
      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      // 逐个控制点复制坐标
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      // 再把节点向量（knots）搬进消息
      Eigen::VectorXd knots = info->position_traj_.getKnot();
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      // 发布轨迹 —— 控制器订阅 planning/bspline，会开始跟踪它
      if (motion_enabled_)
      {
        bspline_pub_->publish(bspline);
        publishLocalPath(info->position_traj_);

        // 最终轨迹已交给控制器：启动非阻塞的最终到达等待。
        //   只有"任务最终目标范围内的最终段"才进入等待；mode2 中间航点由 FSM 推进。
        //   等待不设失败超时，只由控制器确认或上下文切换结束。
        if (final_plan)
        {
          // 绑定本次到达尝试的目标代次/目标位姿/轨迹；等待期间不随 TF 漂移改写。
          beginFinalArrivalWait("final_plan");
          RCLCPP_INFO(node_->get_logger(),
                      "[fsm] event=final_arrival_wait rid=%llu goal_id=%llu traj_id=%d",
                      static_cast<unsigned long long>(replan_rid_),
                      static_cast<unsigned long long>(arrival_wait_.goal_id),
                      info->traj_id_);
        }
        else
        {
          // 新的中间段轨迹替换了旧轨迹：旧最终到达等待不能继续沿用。
          endArrivalWait("non_final_plan");
        }
      }

      // 顺便在 RViz 里画出这条最优轨迹
      visualization_->displayOptimalTraj(info->position_traj_, 0);
    }

    recordReplanResult(plan_success, finish_reason, plan_ms());
    return plan_success;
  }

  // 把当前局部轨迹按固定间隔采样成 Path 发到 local_path 话题（供外部观察 / 录制）
  void SCANReplanFSM::publishLocalPath(const UniformBspline &trajectory)
  {
    UniformBspline traj = trajectory;
    nav_msgs::msg::Path path;
    path.header.stamp = node_->now();
    path.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;

    const double duration = traj.getTimeSum();
    const double sample_dt = duration > 0.0 ? std::max(0.01, std::min(0.05, duration / 200.0)) : 0.01;

    for (double t = 0.0; t <= duration + 1e-6; t += sample_dt)
    {
      const auto pos = traj.evaluateDeBoorT(std::min(t, duration));
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = path.header.frame_id;
      pose.header.stamp = path.header.stamp;
      pose.pose.position.x = pos.x();
      pose.pose.position.y = pos.y();
      pose.pose.position.z = pos.z();
      pose.pose.orientation.w = 1.0;
      pose.pose.orientation.x = 0.0;
      pose.pose.orientation.y = 0.0;
      pose.pose.orientation.z = 0.0;
      path.poses.push_back(pose);
    }

    local_path_pub_->publish(path);
  }

  // 紧急停止：让总管生成一条“停在 stop_pos”的轨迹，并发布出去。
  bool SCANReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos, bool clear_trajectory)
  {
    try
    {

    // 让规划总管生成一条“停在原地”的轨迹
    planner_manager_->EmergencyStop(stop_pos);

    // 下面把这条静止轨迹打包成消息（流程与 callReboundReplan 完全一样）
    auto info = &planner_manager_->local_data_;

    /* publish traj */
    scan_planner_msgs::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;
    bspline.goal_id = goal_context_seq_;
    // 急停停车轨迹不是最终段，不能触发最终到达确认。
    bspline.final_segment = false;
    // cancel 时控制器不执行这条停车轨迹，只清除当前轨迹并等待下一条。
    bspline.clear_trajectory = clear_trajectory;
    current_traj_is_final_segment_ = false;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    // 发布 —— 控制器收到后会立刻刹停
    bspline_pub_->publish(bspline);
    publishLocalPath(info->position_traj_);

    return true;
    }
    catch (const std::bad_alloc &)
    {
      // 【fatal 的唯一判据】停车轨迹只是一条 3×6 控制点 + 几个 Point 的消息，
      //   总共几百字节~几 KB。连它都分配不出来，说明堆里已没有最小可用块，
      //   继续规划 / 收尾都只会再次 bad_alloc。
      //   这是"确定不可恢复"的证据 → 进入进程内终态 error。
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                            "[fsm] event=emergency_stop_failed rid=%llu traj_id=%d "
                            "reason=bad_alloc action=enter_error stop_on_controller_timeout",
                            static_cast<unsigned long long>(replan_rid_),
                            planner_manager_ ? planner_manager_->local_data_.traj_id_ : -1);
      enterFatalError("emergency_stop_bad_alloc");
      return false;
    }
  }

  // 取"本次规划实际要用的"参考系变换。
  //   global_data_ 已是 world 系（由 resume 的 world 快照拟合而来）时返回单位阵，
  //   避免对已经是 world 系的轨迹再做一次 toWorld（双重变换）。
  Eigen::Isometry3d SCANReplanFSM::effectiveReferenceTransform(bool &ok)
  {
    if (global_frame_is_world_)
    {
      ok = true;
      return Eigen::Isometry3d::Identity();
    }
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    ok = lookupReferenceTransform(t);
    return t;
  }

  // 复位参考 TF 的停机/跳变状态（任务边界：pause、任务终结）。
  //   否则 reference_tf_stop_ 一旦置位就再没机会清除（清它的地方只有
  //   EMERGENCY_STOP 的 TF_RECOVERED 分支），resume 后 TF 再丢也不会急停；
  //   reference_tf_missing_since_ 残留则会让下次缺失的 grace 被当成已用尽。
  void SCANReplanFSM::resetReferenceTfStopState()
  {
    const rclcpp::Time zero(0, 0, node_->get_clock()->get_clock_type());
    reference_tf_stop_ = false;
    tf_jump_replan_pending_ = false;
    safety_stop_requested_ = false;
    safety_replan_requested_ = false;
    safety_stop_reason_ = ReplanFailure::NONE;
    reference_tf_stop_since_ = zero;
    reference_tf_missing_since_ = zero;
    // 跳变检测的基准也失效：恢复后重建的轨迹不该再和 pause 前的基准比较。
    have_last_reference_transform_ = false;
  }

  // 查询“参考坐标系 → world 系”的变换（用当前执行中那条路径的坐标系）。
  bool SCANReplanFSM::lookupReferenceTransform(Eigen::Isometry3d &reference_to_world)
  {
    return lookupTransformToWorld(reference_frame_id_, reference_to_world);
  }

  // 按显式 frame_id 查 "frame -> world"。参考系与 world 相同时直接返回单位变换；
  //   TF 查不到、或数据太旧，都算失败。
  //   与 lookupReferenceTransform() 的分工：后者用成员 reference_frame_id_（当前任务），
  //   前者用于"还没被应用的那条路径"（pending），两者可能不是同一个坐标系。
  bool SCANReplanFSM::lookupTransformToWorld(const std::string &frame_id,
                                             Eigen::Isometry3d &frame_to_world)
  {
    frame_to_world.setIdentity();
    if (frame_id == self_inflation_frame_id_)
      return true;
    if (frame_id.empty())
      return false;
    try
    {
      const auto transform = tf_buffer_->lookupTransform(
          self_inflation_frame_id_, frame_id, tf2::TimePointZero);
      // 变换的“新鲜度”：太旧的 TF 不可信，当成拿不到
      const double age = (node_->now() - rclcpp::Time(
          transform.header.stamp, node_->get_clock()->get_clock_type())).seconds();
      if (!referenceTransformFresh(age, reference_tf_max_age_))
        return false;
      frame_to_world = referenceToWorld(transform);
      return true;
    }
    catch (const tf2::TransformException &error)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Reference TF unavailable (%s): %s", frame_id.c_str(), error.what());
      return false;
    }
  }

  // 监控参考坐标系：长时间拿不到就急停；若发生明显跳变（定位修正），
  // 就把当前轨迹作废并触发重规划。返回 true 表示参考系正常。
  bool SCANReplanFSM::monitorReferenceTransform()
  {
    // 每 tick 只查询一次，结果缓存给 EMERGENCY_STOP 复用（见 reference_tf_available_）。
    reference_tf_available_ = false;
    // global_data_ 已是 world 系（resume 的 world 快照）：完全不依赖参考 TF。
    if (global_frame_is_world_)
    {
      reference_tf_available_ = true;
      return true;
    }
    if (navi_mode_ != NAVI_MODE::REFERENCE_PATH || !have_target_)
    {
      // 非 mode3 或没有目标：TF 与本状态机无关，视为"可用"以免误触发恢复判定
      reference_tf_available_ = true;
      return true;
    }

    Eigen::Isometry3d current;
    if (!lookupReferenceTransform(current))
    {
      // 记下“从什么时候开始拿不到”；超过宽限时间就急停
      const rclcpp::Time now = node_->now();
      if (reference_tf_missing_since_.nanoseconds() == 0)
        reference_tf_missing_since_ = now;
      if (referenceTfGraceExpired((now - reference_tf_missing_since_).seconds(),
                                  reference_tf_grace_) &&
          !reference_tf_stop_)
      {
        RCLCPP_ERROR(node_->get_logger(), "Reference TF missing for %.2f s; stopping",
                     reference_tf_grace_);
        reference_tf_stop_ = true;
        // 记录进入 TF 急停的时刻：坡道上速度可能长期降不到 0.1，需要时间兜底
        if (reference_tf_stop_since_.nanoseconds() == 0)
          reference_tf_stop_since_ = now;
        callEmergencyStop(odom_pos_);
        flag_escape_emergency_ = false;
        setStatusReason(ReplanFailure::EMERGENCY_TF_TIMEOUT);
        changeFSMExecState(EMERGENCY_STOP, FsmTransitionCause::SafetyEnter, "TF_TIMEOUT");
      }
      // TF 拿不到时，本 tick 的 end_pt_/mission_goal_pt_ 已经不可信：
      //   立即让 target_valid 失效并清掉控制器确认，避免在宽限期内消费旧确认。
      //   等 TF 恢复后 monitor 会重新置 true，并发布新的最终目标上下文。
      invalidateTaskTarget();
      return false;
    }

    // 拿到了 → 记下"本 tick TF 可用"，供 EMERGENCY_STOP 判定恢复
    reference_tf_available_ = true;
    // 清空“缺失起始时刻”，并按最新变换刷新终点
    reference_tf_missing_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
    end_pt_ = current * reference_end_pt_;
    // 最终目标基准跟随参考系刷新（定位会在世界系里漂移，基准必须同步更新）
    mission_goal_pt_ = end_pt_;
    // 目标点已经能换算到 world 系，最终目标上下文从这里开始才可信。
    status_target_valid_ = true;
    // 目标是否明显移动由 refreshFinalGoalContext() 统一检测并递增 goal_id
    // 执行轨迹期间，参考系若突然跳了一大步，旧轨迹的预测状态已不可信 → 重规划。
    //   基准每 tick 刷新：比较“相邻 tick”，而不是“上次成功规划”；
    //   否则几十秒的缓慢漂移会被累计成一次跳变。
    const bool tf_jumped =
        exec_state_ == EXEC_TRAJ && have_last_reference_transform_ &&
        referenceTransformJumped(last_reference_to_world_, current, odom_pos_,
                                 reference_tf_jump_horizontal_, reference_tf_jump_vertical_,
                                 reference_tf_jump_yaw_);
    // 用完就刷新：下一 tick 比的是这一 tick 的 TF。
    last_reference_to_world_ = current;
    if (tf_jumped)
    {
      // 参考系跳变：旧轨迹的预测状态已不可信。
      //   不再停车等待新 /global_path：从实测位姿重新规划一次，
      //   失败回到普通规划路径，不进入 EMERGENCY_STOP 的等路径分支。
      resume_waypoints_.clear();
      // 参考系跳变：旧目标/旧轨迹的控制器确认与等待一并作废
      resetControllerArrival();
      tf_jump_replan_pending_ = true;
      changeFSMExecState(REPLAN_TRAJ, FsmTransitionCause::InternalProgress, "TF_CHANGED");
    }
    return true;
  }

  // ==========================================================================
  // 运行时限速
  //
  // fsm.speed_limit 在启动时设置 manager/optimizer 的运行时上限，并发布
  // planning/speed_limit 供控制器限幅；启动硬顶仍然由 manager/optimizer 的
  // base 上限和控制器自己的 max_vx 保证。
  // 运行时通过 /local_planner/set_speed_limit 只改动运行时限速，不改启动硬顶。
  // ==========================================================================
  void SCANReplanFSM::speedLimitInputCallback(
      const std_msgs::msg::Float64::ConstSharedPtr msg)
  {
    if (!msg || !std::isfinite(msg->data) || msg->data <= 0.0)
    {
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 2000,
          "[speed] ignore invalid value on /local_planner/set_speed_limit; "
          "expected a positive finite Float64");
      return;
    }
    applyRuntimeSpeedLimit(msg->data, "topic");
  }

  void SCANReplanFSM::applyRuntimeSpeedLimit(double requested, const char *source)
  {
    if (!planner_manager_)
      return;

    const double old_effective = current_speed_limit_;
    planner_manager_->setRuntimeLimits(requested, planner_manager_->baseMaxAcc());
    const double effective = planner_manager_->currentMaxVel();
    current_speed_limit_ = effective;
    publishSpeedLimit();

    RCLCPP_INFO(node_->get_logger(),
                "[speed] event=limit_change requested=%.2f effective=%.2f hard=%.2f source=%s",
                requested, effective, planner_manager_->baseMaxVel(),
                source ? source : "unknown");

    if (exec_state_ == EXEC_TRAJ &&
        std::fabs(effective - old_effective) > 1e-3)
      speed_replan_pending_ = true;
  }

  void SCANReplanFSM::publishSpeedLimit()
  {
    if (!speed_limit_pub_)
      return;
    std_msgs::msg::Float64 msg;
    msg.data = current_speed_limit_ > 0.0 ? current_speed_limit_ : 0.0;
    speed_limit_pub_->publish(msg);
  }

  // 原子地写入本轮局部目标。四个值必须同进同退：
  //   local_target_pt_            本轮目标点
  //   target_t                    本轮目标在全局轨迹上的时刻（调用方局部变量）
  //   local_target_is_traj_end_   是否就是全局轨迹末端（最终目标段豁免）
  //   global_data_.last_progress_time_  初始引导的采样终点
  // 根因 B 就是 target_t 改了、last_progress_time_ 没改；统一入口后不会再漏。
  void SCANReplanFSM::setLocalTarget(const Eigen::Vector3d &point, double t,
                                     bool is_traj_end, double &target_t)
  {
    local_target_pt_ = point;
    target_t = t;
    local_target_is_traj_end_ = is_traj_end;
    planner_manager_->global_data_.last_progress_time_ = t;
  }

  // 取“局部目标点”：沿全局轨迹往前走大约 planning_horizon_ 米，
  // 把那个点作为这一轮规划的局部目标（而不是一路直奔最终终点）。
  // 若该点正好在障碍里，就前后找一个能站人的点代替。
  // navi_mode=3 时全局轨迹给在“参考坐标系”下，这里会先换算到 world 系；
  // 换算不成功（TF 不可用或过旧）则返回 false，本轮规划直接放弃。
  bool SCANReplanFSM::getLocalTarget()
  {
    last_target_failure_ = ReplanFailure::NONE;
    Eigen::Isometry3d reference_to_world = Eigen::Isometry3d::Identity();
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      // global_data_ 已是 world 系（resume 的 world 快照）时返回单位阵，
      // 避免对 world 系轨迹再做一次 toWorld。
      bool ok = false;
      reference_to_world = effectiveReferenceTransform(ok);
      if (!ok)
      {
        last_target_failure_ = ReplanFailure::TF_UNAVAILABLE;
        return false;
      }
      planning_reference_to_world_ = reference_to_world;
      if (!global_frame_is_world_)
        end_pt_ = reference_to_world * reference_end_pt_;
    }
    auto toWorld = [&](const Eigen::Vector3d &reference_point) {
      // global_frame_is_world_ 为 true 时 global_data_ 已经是 world 快照
      //   （目标被 adjust 调整后重建），不能再乘一次 reference_to_world。
      return scan_planner::referencePointToWorld(
          reference_to_world, reference_point, global_frame_is_world_);
    };
    planner_manager_->setReferenceTransform(reference_to_world);
    const double max_vel = planner_manager_->pp_.max_vel_;
    const double max_acc = planner_manager_->pp_.max_acc_;
    const double duration = planner_manager_->global_data_.global_duration_;

    // 【护栏】没有可用的全局轨迹时不能往下算：duration<=0 时 projectOntoPath /
    //   findForwardTarget 会退化成取 global_traj_.evaluate(0)，也就是**上一条**全局
    //   轨迹的起点（这些路径只把 duration 清零，轨迹对象还在）。
    //   那会让局部目标指向机身身后/远处的旧起点，规划"成功"后真的把机器人开回去，
    //   而且失败计数一次都不涨。正常流程里 have_target_ 为真时 duration 必然 >0，
    //   这里兜的是"全局轨迹退化/为空"的异常态：老老实实失败，交给重试链路。
    if (duration <= 1e-3)
    {
      last_target_failure_ = ReplanFailure::GLOBAL_TRAJ_FAILED;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "[fsm] event=no_global_traj rid=%llu",
                           static_cast<unsigned long long>(replan_rid_));
      return false;
    }

    // 【地图一致性】前视距离不能超过局部地图真正可信的范围。
    double horizon = planning_horizon_;
    if (planner_manager_ && planner_manager_->grid_map_)
    {
      const Eigen::Vector3d range = planner_manager_->grid_map_->getLocalUpdateRange();
      horizon = scan_planner::clampLocalHorizon(
          planning_horizon_, range(0), range(1), self_double_cylinder_radius_, 0.5);
    }
    else
    {
      horizon = std::max(0.5, horizon);
    }
    if (horizon + 1e-6 < planning_horizon_)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[getLocalTarget] planning_horizon %.2f m exceeds local map range; "
                           "clamped to %.2f m",
                           planning_horizon_, horizon);
    }

    // 采样步长：把规划视野长度分成 20 份
    double t_step = max_vel > 1e-6 ? horizon / 20.0 / max_vel : 0.01;
    t_step = std::max(t_step, 0.01);

    // 纯函数：路径投影 + 前视目标 + 被占时的前后替代点。
    auto world_path = [&](double t) {
      return toWorld(planner_manager_->global_data_.getPosition(t));
    };

    // mode3 所有局部规划的起点统一定义为：
    //   x/y = 当前真机 odom 的 x/y，z = 参考轨迹在机器人 XY 处的参考高度。
    // 这样 LIO 的 z 漂移只影响观测，不再把本次规划的起点和整条局部轨迹带低；
    // z 向速度/加速度也不作为 B 样条边界（地面底盘不执行 z 向速度）。
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      start_pt_.head<2>() = odom_pos_.head<2>();
      scan_planner::setStartHeightFromReferencePathXY(
          world_path, duration, t_step, start_pt_);
      start_vel_.z() = 0.0;
      start_acc_.z() = 0.0;
    }

    const auto projection = scan_planner::projectOntoPath(
        world_path, duration, t_step, start_pt_);
    const double t_proj = projection.t_proj;

    // 【根治 CLOSE_TO_GOAL 退化】"走不满 horizon 时的兜底点"必须取
    // **全局轨迹的真实末端**，不能取 end_pt_：
    //   end_pt_ 是任务最终目标，可能远在轨迹之外（例如目标被占、轨迹被截断），
    //   拿它当兜底会让局部目标落到轨迹外、还可能正好在障碍里。
    const Eigen::Vector3d traj_end_pt = world_path(duration);
    const auto forward_target = scan_planner::findForwardTarget(
        world_path, duration, t_proj, horizon, t_step, traj_end_pt);
    double target_t = forward_target.t;
    const bool target_found = forward_target.found;
    const double forward_t = target_found ? target_t : duration;
    setLocalTarget(forward_target.point, forward_t, forward_t >= duration - 1e-3, target_t);

    // 小工具：查询某个点是否被障碍占据（查询时带上朝向）
    auto targetOccupancy = [&](const Eigen::Vector3d &pt) {
      return planner_manager_->grid_map_->getInflateOccupancy(pt, estimateYawFromSegment(odom_pos_, pt));
    };

    // 【原始策略】局部目标被占：沿全局轨迹从 target_t 开始前/后搜索第一个自由点。
    //   不限制 1.5m 弧长、不限制 z span/z step、不做“离机器人太近”过滤；
    //   找不到自由点时保留原局部目标继续规划（不返回 NO_FREE_TARGET）。
    if (targetOccupancy(local_target_pt_) != 0)
    {
      const Eigen::Vector3d original_target = local_target_pt_;
      const double original_target_t = target_t;
      bool found = false;
      double adjusted_t = target_t;
      Eigen::Vector3d adjusted_target = original_target;
      const double backward_limit = std::max(0.0, t_proj);
      for (double dt = 0.0; dt <= duration; dt += t_step)
      {
        const double t_forward = target_t + dt;
        if (t_forward <= duration)
        {
          const Eigen::Vector3d pt = world_path(t_forward);
          if (targetOccupancy(pt) == 0)
          {
            found = true;
            adjusted_t = t_forward;
            adjusted_target = pt;
            break;
          }
        }
        const double t_backward = target_t - dt;
        if (t_backward >= backward_limit)
        {
          const Eigen::Vector3d pt = world_path(t_backward);
          if (targetOccupancy(pt) == 0)
          {
            found = true;
            adjusted_t = t_backward;
            adjusted_target = pt;
            break;
          }
        }
      }
      if (found)
      {
        setLocalTarget(adjusted_target, adjusted_t,
                       adjusted_t >= duration - 1e-3, target_t);
        const double jump = (adjusted_target - original_target).norm();
        const double dz = adjusted_target.z() - original_target.z();
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[fsm] event=local_target_fallback rid=%llu from=(%.2f,%.2f,%.2f) "
                             "to=(%.2f,%.2f,%.2f) jump=%.2fm dz=%.2fm t=%.2f->%.2f",
                             static_cast<unsigned long long>(replan_rid_),
                             original_target(0), original_target(1), original_target(2),
                             adjusted_target(0), adjusted_target(1), adjusted_target(2),
                             jump, dz, original_target_t, adjusted_t);
      }
      else
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[fsm] event=local_target_no_fallback rid=%llu target=(%.2f,%.2f,%.2f) "
                             "reason=no_free_point (original forward/back search, keep occupied target)",
                             static_cast<unsigned long long>(replan_rid_),
                             original_target(0), original_target(1), original_target(2));
        // 原始仓库行为：保留被占的 local_target_pt_，继续交给优化器。
      }
      // 局部目标只影响“这一轮往哪走”，不改全局路径与最终终点。
    }

    // 根因 B 的一致性护栏：本轮局部目标、last_progress_time_ 和
    // local_target_is_traj_end_ 必须由 setLocalTarget() 同步更新。
    // 这里保留一次显式检查，防止未来新增分支再次出现“只改 target_t”的漏写。
    {
      const double progress_t = planner_manager_->global_data_.last_progress_time_;
      if (std::abs(progress_t - target_t) > 1e-6)
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "[fsm] event=local_target_progress_mismatch rid=%llu "
                             "target_t=%.3f progress_t=%.3f; correcting",
                             static_cast<unsigned long long>(replan_rid_),
                             target_t, progress_t);
        planner_manager_->global_data_.last_progress_time_ = target_t;
      }
    }

    // ---- z 轴诊断（info 级可定位）----
    //   现场出现过"轨迹控制点升到 4 m 高空、而机身水平"的情况，但原日志只记 x/y，
    //   无法判断 z 是在哪一环引入的。这里留下三处 z：
    //     robot_z   : 机体当前高度
    //     target_z  : 局部目标高度（本轮要去的点）
    //     traj_end_z: 全局轨迹真实末端高度
    //   以及两个偏差。偏差过大时用 WARN 立刻暴露，正常时低频 INFO 看走势。
    {
      const double dz_target = local_target_pt_(2) - odom_pos_(2);
      const double dz_traj_end = traj_end_pt(2) - odom_pos_(2);
      if (std::abs(dz_target) > kLocalTargetZJump || std::abs(dz_traj_end) > kLocalTargetZJump)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "[fsm] event=local_target_z_jump rid=%llu mode=%d robot_z=%.2f "
                    "target=(%.2f,%.2f,%.2f) dz_target=%.2f "
                    "traj_end=(%.2f,%.2f,%.2f) dz_traj_end=%.2f goal_z=%.2f traj_end_flag=%d",
                    static_cast<unsigned long long>(replan_rid_), navi_mode_,
                    odom_pos_(2),
                    local_target_pt_(0), local_target_pt_(1), local_target_pt_(2), dz_target,
                    traj_end_pt(0), traj_end_pt(1), traj_end_pt(2), dz_traj_end,
                    end_pt_(2), static_cast<int>(local_target_is_traj_end_));
      }
      else
      {
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                             "[fsm] event=local_target rid=%llu mode=%d "
                             "robot=(%.2f,%.2f,%.2f) target=(%.2f,%.2f,%.2f) dz=%.2f "
                             "traj_end=(%.2f,%.2f,%.2f) traj_end_flag=%d",
                             static_cast<unsigned long long>(replan_rid_), navi_mode_,
                             odom_pos_(0), odom_pos_(1), odom_pos_(2),
                             local_target_pt_(0), local_target_pt_(1), local_target_pt_(2), dz_target,
                             traj_end_pt(0), traj_end_pt(1), traj_end_pt(2),
                             static_cast<int>(local_target_is_traj_end_));
      }
    }

    // 如果局部目标已经非常接近最终终点（进入刹车距离之内）
    const double braking_distance = max_acc > 1e-6
        ? (max_vel * max_vel) / (2.0 * max_acc)
        : std::numeric_limits<double>::infinity();
    if ((end_pt_ - local_target_pt_).norm() < braking_distance)
    {
      // local_target_vel_ = (end_pt_ - init_pt_).normalized() * planner_manager_->pp_.max_vel_ * (( end_pt_ - local_target_pt_ ).norm() / ((planner_manager_->pp_.max_vel_*planner_manager_->pp_.max_vel_)/(2*planner_manager_->pp_.max_acc_)));
      // cout << "A" << endl;
      // 局部目标速度设为 0 —— 表示“到达后要停下”
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    // 否则
    else
    {
      // 局部目标速度 = 全局轨迹在该时刻的速度（保持匀速通过）
      local_target_vel_ = planner_manager_->global_data_.getVelocity(target_t);
      local_target_vel_ = reference_to_world.linear() * local_target_vel_;
      if (local_target_vel_.norm() > max_vel)
        local_target_vel_ = local_target_vel_.normalized() * max_vel;
      // cout << "AA" << endl;
    }
    return true;
  }

  SCANReplanFSM::~SCANReplanFSM()
  {
    if (node_)
      logRunSummary("shutdown_summary");
  }


} // namespace scan_planner
