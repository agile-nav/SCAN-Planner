// ============================================================================
// 文件：src/planner/plan_manage/src/closed_loop_controller.cpp
//
// 【这个文件是干什么的】
//   “闭环控制器”。它是规划器和机器人之间的“司机”：
//   订阅规划器算出的轨迹，每 10 毫秒算一次速度指令 cmd_vel 发给底盘。
//   之所以叫“闭环”，是因为它一边看轨迹、一边用真实位置纠偏。
//
// 【它订阅/发布什么】
//   订阅 planning/bspline —— 规划器给的轨迹
//   订阅 body_pose         —— 我现在真实的位置（用于纠偏）
//   订阅 planning/final_goal —— FSM 给出的最终目标上下文
//   发布 cmd_vel           —— 速度指令（前进/横移/转向）
//   发布 planning/execution_frozen —— 告诉规划器“我在原地转向，先暂停轨迹”
//   发布 planning/controller_fallback —— 执行层兜底锁存/恢复请求（recovery_id）
//   发布 planning/goal_arrived —— 最终目标附近主动停稳后的到达确认
// ============================================================================
#include <algorithm>
#include <limits>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <scan_planner_msgs/msg/bspline.hpp>
#include <scan_planner_msgs/msg/controller_fallback.hpp>
#include <scan_planner_msgs/msg/final_goal.hpp>
#include <scan_planner_msgs/msg/goal_arrival.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

#include "bspline_opt/uniform_bspline.h"
#include "plan_manage/controller_diagnostics.h"

namespace scan_planner
{
// 控制器类。继承 rclcpp::Node 表示它本身就是一个 ROS 节点。
class ClosedLoopController : public rclcpp::Node
{
public:
  // 构造函数：节点取名 closed_loop_controller，读取参数（前瞻时间、增益、限速等），
  // 然后订阅轨迹和里程计，并创建一个 10ms 的定时器去执行 cmdCallback()。
  ClosedLoopController() : Node("closed_loop_controller")
  {
    // 前瞻时间：看点时看 0.8 秒之后的轨迹点，避免转向滞后
    time_forward_ = declare_parameter<double>("time_forward", 0.8);
    // 朝向误差超过这个角度(弧度) → 先原地转向、暂停前进
    heading_error_threshold_ = declare_parameter<double>("heading_error_threshold", 0.8);
    // 位置纠偏增益：位置误差 → 附加速度
    kp_pos_ = declare_parameter<double>("kp_pos", 0.8);
    // 转向增益：朝向误差 → 转向角速度
    kp_yaw_ = declare_parameter<double>("kp_yaw", 1.5);
    // 前进/横移/转向的速度上限（转向另有硬上限）
    max_vx_ = declare_parameter<double>("max_vx", 0.75);
    max_vy_ = declare_parameter<double>("max_vy", 0.35);
    // 取参数值与硬上限中的较小者，保证不超过底盘能力
    max_vyaw_ = std::min(declare_parameter<double>("max_vyaw", 1.0), kMaxVYawLimit);
    // 最终到达容差（米）：两种到点判据共用。
    //   current 模式比较机器人到最终轨迹末端的距离；
    //   legacy_3099824 模式比较机器人到最终目标的距离。
    finish_dist_ = declare_parameter<double>("finish_dist", 0.1);
    // 到点判据：
    //   current        = 最终段轨迹执行完成且位置进入 finish_dist 才确认；
    //   legacy_3099824 = 保留 3099824 的目标锁存/最终接近逻辑，但改成
    //                    机器人距最终目标 < finish_dist 即确认，不再要求速度阈值和保持时间。
    // 缺省先使用 legacy_3099824 判据；current 判据仍保留，可由参数/launch 显式切回。
    final_arrival_policy_name_ =
        declare_parameter<std::string>("final_arrival_policy", "legacy_3099824");
    if (final_arrival_policy_name_ == "3099824")
      final_arrival_policy_name_ = "legacy_3099824";
    if (final_arrival_policy_name_ == "current")
      use_legacy_3099824_ = false;
    else if (final_arrival_policy_name_ == "legacy_3099824")
      use_legacy_3099824_ = true;
    else
      throw std::runtime_error(
          "final_arrival_policy must be 'current' or 'legacy_3099824'");
    // 最终接近区半径：机器人到最终目标或当前轨迹末端到最终目标进入该半径后，
    // 航向保护不再阻塞位置推进，控制器优先完成最终停车。
    final_approach_radius_ = declare_parameter<double>("final_approach_radius", 1.0);
    // 参考时刻最多超前实测进度多少秒（0 表示不跟随）
    time_lead_ = declare_parameter<double>("time_lead", 0.2);
    // 非最终局部轨迹的后继缺失兜底：按实际速度/剩余弧长动态判断，不再等待轨迹末端
    // 突然清零。正常收到替换轨迹时不会触发；它只作为执行层兜底。
    fallback_stop_enabled_ = declare_parameter<bool>("fallback_stop_enabled", true);
    // 紧急制动减速度、响应延迟和安全余量必须按实际底盘标定；这里用保守默认值。
    fallback_stop_decel_ = declare_parameter<double>("fallback_stop_decel", 1.5);
    fallback_stop_latency_ = declare_parameter<double>("fallback_stop_latency", 0.2);
    fallback_stop_margin_ = declare_parameter<double>("fallback_stop_margin", 0.1);
    if (fallback_stop_enabled_ &&
        (!std::isfinite(fallback_stop_decel_) || fallback_stop_decel_ <= 0.0 ||
         !std::isfinite(fallback_stop_latency_) || fallback_stop_latency_ < 0.0 ||
         !std::isfinite(fallback_stop_margin_) || fallback_stop_margin_ < 0.0))
    {
      RCLCPP_ERROR(
          get_logger(),
          "[ctrl] invalid fallback_stop parameters (decel=%.3f latency=%.3f margin=%.3f); "
          "fallback disabled",
          fallback_stop_decel_, fallback_stop_latency_, fallback_stop_margin_);
      fallback_stop_enabled_ = false;
    }
    // 外部使能（/motion_enabled）的初始值：真机默认 false（等遥控器 START）；
    // 仿真没有遥控器，launch 把它置 true，否则控制器一直不发 /cmd_vel。
    motion_enabled_default_ = declare_parameter<bool>("motion_enabled_default", false);
    motion_enabled_ = motion_enabled_default_;

    // 订阅规划器发布的轨迹
    bspline_sub_ = create_subscription<scan_planner_msgs::msg::Bspline>(
        "planning/bspline", 10,
        std::bind(&ClosedLoopController::bsplineCallback, this, std::placeholders::_1));
    // 订阅里程计（真实位置，用于纠偏）
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "body_pose", rclcpp::SensorDataQoS(),
        std::bind(&ClosedLoopController::odomCallback, this, std::placeholders::_1));
    // 发布速度指令给底盘
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 20);
    // 发布“冻结”信号：告诉规划器先别推进轨迹
    execution_frozen_pub_ = create_publisher<std_msgs::msg::Bool>("planning/execution_frozen", 10);
    // 订阅 FSM 发布的最终目标上下文；valid=false 表示当前没有可信最终目标
    final_goal_sub_ = create_subscription<scan_planner_msgs::msg::FinalGoal>(
        "planning/final_goal", rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&ClosedLoopController::finalGoalCallback, this, std::placeholders::_1));
    // 最终到点确认：控制器确认停稳后发布一次，FSM 校验 goal_id / traj_id 后收尾
    goal_arrived_pub_ = create_publisher<scan_planner_msgs::msg::GoalArrival>(
        "planning/goal_arrived", rclcpp::QoS(10).reliable());
    // 执行层兜底→FSM：显式请求规划器丢弃旧局部轨迹并进入急停恢复。
    //   transient_local 让晚启动/重启的 FSM 也能拿到当前锁存状态；recovery_id
    //   是控制器接受恢复轨迹的唯一因果凭据，不再用固定距离或 goal_id 猜测。
    controller_fallback_pub_ =
        create_publisher<scan_planner_msgs::msg::ControllerFallback>(
            "planning/controller_fallback", rclcpp::QoS(1).reliable().transient_local());
    // 外部使能：/motion_enabled；false 时不下发 /cmd_vel；默认 QoS（KEEP_LAST(10)+RELIABLE+VOLATILE，不锁存）
    motion_enabled_sub_ = create_subscription<std_msgs::msg::Bool>(
        "motion_enabled", rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          const bool enabled = msg && msg->data;
          if (enabled != motion_enabled_)
          {
            RCLCPP_INFO(get_logger(), "[ctrl] event=motion_enabled enabled=%d",
                        static_cast<int>(enabled));
          }
          motion_enabled_ = enabled;
        });
    // 运行时限速：由规划器通过 fsm.speed_limit 下发；这里做最后一道限幅。
    //   0 或非法值表示“没有收到限速”，继续用配置里的 max_vx/max_vy。
    speed_limit_sub_ = create_subscription<std_msgs::msg::Float64>(
        "planning/speed_limit", rclcpp::QoS(1).reliable().transient_local(),
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
          if (msg && std::isfinite(msg->data) && msg->data > 0.0)
            runtime_speed_limit_ = msg->data;
        });
    // 任务控制：/mission/control（"pause" 停 / "resume" 继续）；命令类话题，不锁存
    mission_control_sub_ = create_subscription<std_msgs::msg::String>(
        "/mission/control", rclcpp::QoS(10).reliable(),
        [this](const std_msgs::msg::String::ConstSharedPtr msg) {
          if (msg->data == "pause" && !paused_)
          {
            paused_ = true;
            RCLCPP_WARN(get_logger(), "[ctrl] event=paused paused=1");
          }
          else if (msg->data == "resume" && paused_)
          {
            paused_ = false;
            RCLCPP_INFO(get_logger(), "[ctrl] event=paused paused=0");
          }
        });
    // 1 Hz 诊断话题（纯观测）：事件日志之外，把连续变化的控制量也留下来。
    //   transient_local：晚加入的订阅者也能拿到最近一帧。
    diagnostics_pub_ = create_publisher<std_msgs::msg::String>(
        "closed_loop_controller/diagnostics",
        rclcpp::QoS(1).reliable().transient_local());
    // 每 10ms 执行一次控制计算
    cmd_timer_ = create_wall_timer(std::chrono::milliseconds(10),
                                   std::bind(&ClosedLoopController::cmdCallback, this));
    // 启动自检：确认冻结信号（/planning/execution_frozen）的另一端接上了。
    //   话题名不一致/混合版本时两端都不会报错，只能靠这里发现（见 checkExecutionLink）。
    startup_link_timer_ = create_wall_timer(
        std::chrono::seconds(5),
        std::bind(&ClosedLoopController::checkExecutionLink, this));
    // 1 Hz 诊断发布；即使没有轨迹/未使能也持续发，便于判断“卡在哪一步”。
    diagnostics_timer_ = create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&ClosedLoopController::publishDiagnostics, this));
    last_update_time_ = now();
    // 打印一行启动日志，带上关键阈值，后续事件日志可对照。
    RCLCPP_INFO(get_logger(),
                "[ctrl] event=startup heading_threshold=%.2f max_vx=%.2f max_vy=%.2f "
                "max_vyaw=%.2f time_forward=%.2f time_lead=%.2f final_radius=%.2f "
                "final_arrival_policy=%s diag_period=1.0s",
                heading_error_threshold_, max_vx_, max_vy_, max_vyaw_,
                time_forward_, time_lead_, final_approach_radius_,
                final_arrival_policy_name_.c_str());
  }

private:
  static constexpr double kMaxVYawLimit = 1.2;

  // 把角度规整到 [-π, π]，避免“359 度和 1 度其实很接近”这类计算错误。
  // 把角度规整到 [-π, π]（359° 和 1° 其实是同一个方向）
  static double normalizeAngle(double angle)
  {
    // 角度太大 → 减一圈
    while (angle > M_PI) angle -= 2.0 * M_PI;
    // 角度太小 → 加一圈
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
  }

  // 限制二维向量长度不超过 max_norm（防止速度指令超过底盘上限）。
  // 限制二维速度向量长度不超过上限
  static Eigen::Vector2d clampNorm(const Eigen::Vector2d &value, double max_norm)
  {
    // 先算向量长度
    const double norm = value.norm();
    // 没超就原样返回；超了就按比例缩小到上限
    return (norm <= max_norm || norm < 1e-6) ? value : value / norm * max_norm;
  }

  // 估算“当前应该朝哪个方向”：看向轨迹前方 time_forward_ 秒处的点
  double estimateDesiredYaw(double t_cur, const Eigen::Vector3d &pos_des) const
  {
    // 前瞻时刻（不能超过轨迹末尾）
    const double t_look = std::min(traj_duration_, t_cur + time_forward_);
    // 前瞻点相对当前位置的向量，就是期望的前进方向
    Eigen::Vector3d direction = traj_[0].evaluateDeBoorT(t_look) - pos_des;
    // 前瞻点离当前位置太近（几乎重合）→ 改用速度方向
    if (direction.head<2>().squaredNorm() < 1e-4)
      // 用当前时刻的速度方向作为朝向
      direction = traj_[1].evaluateDeBoorT(t_cur);
    return direction.head<2>().squaredNorm() < 1e-4
        // 还是退化的话就用里程计朝向；否则用 atan2 算出方向角
        ? odom_yaw_ : std::atan2(direction.y(), direction.x());
  }

  // 把机器人当前位置投影到当前轨迹上，返回对应时刻（窗口化，避免轨迹自交时跳到另一支；
  //   只比较 xy —— 轨迹与 odom 在 z 上有约 0.14 m 系统性偏置）。
  //   窗口 [-1.0, +1.0] 秒：与 FSM 侧 projectOdomToTrajParam 保持一致，
  //   否则"控制器以为的进度"和"规划器以为的进度"会差出几秒，冻结/超前判定互相打架。
  double projectOntoTrajClamped(const Eigen::Vector3d &p, double t0) const
  {
    const double lo = std::max(0.0, t0 - 1.0);
    const double hi = std::min(traj_duration_, t0 + 1.0);
    double t_best = std::clamp(t0, 0.0, traj_duration_);
    double d_best = std::numeric_limits<double>::max();
    constexpr double step = 0.02;
    for (double t = lo; t <= hi + 1e-9; t += step)
    {
      const double d = (traj_[0].evaluateDeBoorT(t).head<2>() - p.head<2>()).squaredNorm();
      if (d < d_best)
      {
        d_best = d;
        t_best = t;
      }
    }
    return t_best;
  }

  // 为“没有后继轨迹”兜底预计算当前轨迹的弧长/速度缓存：
  //   旧轨迹的末端是带速的，所以不能等走到末端再把 cmd_vel 置零；必须提前按
  //   剩余弧长和实际/剩余最大速度判断是否已到必须制动的截止点。
  //   这里只做一次性采样，供每拍 O(logN) 查询；不依赖规划器。
  void rebuildTrajectoryArcData()
  {
    traj_arc_t_.clear();
    traj_arc_s_.clear();
    traj_arc_vmax_suffix_.clear();
    traj_arc_total_length_ = 0.0;
    if (!(traj_duration_ > 1e-6))
      return;

    constexpr double kSampleDt = 0.02;
    std::vector<double> times;
    for (double t = 0.0; t < traj_duration_ - 1e-9; t += kSampleDt)
      times.push_back(t);
    times.push_back(traj_duration_);
    if (times.size() < 2)
      return;

    std::vector<double> speeds;
    speeds.reserve(times.size());
    Eigen::Vector3d prev = traj_[0].evaluateDeBoorT(times.front()).head<3>();
    double arc = 0.0;
    for (size_t i = 0; i < times.size(); ++i)
    {
      const double t = times[i];
      const Eigen::Vector3d pos = traj_[0].evaluateDeBoorT(t).head<3>();
      if (i > 0)
        arc += (pos - prev).head<2>().norm();
      const double speed = traj_[1].evaluateDeBoorT(t).head<2>().norm();
      traj_arc_t_.push_back(t);
      traj_arc_s_.push_back(arc);
      speeds.push_back(std::isfinite(speed) ? speed : 0.0);
      prev = pos;
    }
    traj_arc_total_length_ = arc;

    // 后缀最大速度：用于保守地估计“剩余轨迹上可能达到的最大速度”。
    traj_arc_vmax_suffix_.assign(times.size(), 0.0);
    double running_max = 0.0;
    for (size_t i = times.size(); i-- > 0;)
    {
      running_max = std::max(running_max, speeds[i]);
      traj_arc_vmax_suffix_[i] = running_max;
    }
  }

  // 返回轨迹时刻 t 所在采样区间左端的下标。
  size_t arcLowerIndex(double t) const
  {
    if (traj_arc_t_.empty())
      return 0;
    const double tc = std::clamp(t, 0.0, traj_duration_);
    auto it = std::upper_bound(traj_arc_t_.begin(), traj_arc_t_.end(), tc);
    if (it == traj_arc_t_.begin())
      return 0;
    size_t idx = static_cast<size_t>(it - traj_arc_t_.begin() - 1);
    if (idx >= traj_arc_t_.size())
      idx = traj_arc_t_.size() - 1;
    return idx;
  }

  // 从机器人实际在轨迹上的投影 t 到轨迹末端的剩余弧长（xy）。
  double remainingTrajectoryLength(double t) const
  {
    if (traj_arc_t_.empty())
      return 0.0;
    const double tc = std::clamp(t, 0.0, traj_duration_);
    const size_t idx = arcLowerIndex(tc);
    double s = traj_arc_s_[idx];
    if (idx + 1 < traj_arc_t_.size() && traj_arc_t_[idx + 1] > traj_arc_t_[idx])
    {
      const double alpha =
          std::clamp((tc - traj_arc_t_[idx]) / (traj_arc_t_[idx + 1] - traj_arc_t_[idx]),
                     0.0, 1.0);
      s += alpha * (traj_arc_s_[idx + 1] - traj_arc_s_[idx]);
    }
    return std::max(0.0, traj_arc_total_length_ - s);
  }

  // 剩余轨迹（含当前区间）上的最大水平速度，用来留出未来加速的制动余量。
  double remainingTrajectoryMaxSpeed(double t) const
  {
    if (traj_arc_vmax_suffix_.empty())
      return 0.0;
    return traj_arc_vmax_suffix_[arcLowerIndex(t)];
  }

  // 控制器确认最终到达：满足当前到点判据后立即发布一次。
  // FSM 会用 goal_id / traj_id 做最后一层校验，避免旧目标、旧轨迹的确认被消费。
  void publishGoalArrived()
  {
    if (!goal_arrived_pub_)
      return;
    const Eigen::Vector3d &target =
        use_legacy_3099824_ ? final_goal_ : arrival_target_;
    scan_planner_msgs::msg::GoalArrival msg;
    msg.goal_id = goal_id_;
    msg.traj_id = traj_id_;
    msg.stamp = now();
    goal_arrived_pub_->publish(msg);
    RCLCPP_INFO(get_logger(),
                "[ctrl] event=goal_arrived policy=%s goal_id=%llu traj_id=%lld "
                "target=(%.2f,%.2f,%.2f) goal_error=%.3f",
                final_arrival_policy_name_.c_str(),
                static_cast<unsigned long long>(goal_id_),
                static_cast<long long>(traj_id_),
                target.x(), target.y(), target.z(), final_goal_error_);
  }

  // FSM 的最终目标上下文。
  //   valid=false 只在"当前没有可信最终目标"（中间航点/暂停/任务结束/TF 无效）时发布；
  //   此时不再产生新的到点确认。已经产生的到达锁存不会被 invalid 清掉，
  //   否则任务结束后清目标会让控制器重新沿旧轨迹运动。
  void finalGoalCallback(const scan_planner_msgs::msg::FinalGoal::ConstSharedPtr msg)
  {
    if (!msg)
      return;
    const Eigen::Vector3d goal(msg->goal.x, msg->goal.y, msg->goal.z);
    if (!msg->valid || !goal.allFinite())
    {
      if (goal_valid_)
      {
        RCLCPP_INFO(get_logger(),
                    "[ctrl] event=final_goal_valid valid=0 goal_id=%llu arrived_latched=%d",
                    static_cast<unsigned long long>(goal_id_),
                    static_cast<int>(final_arrived_));
      }
      goal_valid_ = false;
      final_approach_ = false;
      final_target_locked_ = false;
      return;
    }

    const bool goal_id_changed = !goal_valid_ || msg->goal_id != goal_id_;
    const double goal_pose_delta = (goal - final_goal_).head<2>().norm();

    // legacy_3099824：进入最终接近后锁存目标位姿，本轮内忽略同 goal_id 的漂移更新。
    if (use_legacy_3099824_ && goal_valid_ && final_target_locked_ &&
        msg->goal_id == goal_id_ && msg->goal_id == final_target_goal_id_)
    {
      RCLCPP_DEBUG(get_logger(),
                   "[ctrl] event=final_goal_pose_ignored goal_id=%llu "
                   "locked_goal=(%.2f,%.2f,%.2f) new_goal=(%.2f,%.2f,%.2f)",
                   static_cast<unsigned long long>(goal_id_),
                   final_goal_.x(), final_goal_.y(), final_goal_.z(),
                   goal.x(), goal.y(), goal.z());
      return;
    }

    goal_valid_ = true;
    goal_id_ = msg->goal_id;
    final_goal_ = goal;

    if (goal_id_changed)
    {
      // 真正换目标：旧的最终轨迹和到达状态作废，等待规划器下发新轨迹。
      //   legacy 模式同时解除目标锁存；current 模式本来就不锁存目标位姿。
      final_target_locked_ = false;
      final_approach_ = false;
      RCLCPP_INFO(get_logger(),
                  "[ctrl] event=final_goal goal_id=%llu valid=1 goal=(%.2f,%.2f,%.2f) "
                  "arrived_latched=%d",
                  static_cast<unsigned long long>(goal_id_),
                  final_goal_.x(), final_goal_.y(), final_goal_.z(),
                  static_cast<int>(final_arrived_));
    }
    else if (goal_pose_delta > 1e-4)
    {
      // 同一 goal_id 的世界坐标更新（TF/定位漂移）：
      //   current        模式不锁存 FinalGoal 位姿，到达目标固定在最终轨迹末端；
      //   legacy_3099824 模式若尚未锁存目标，允许接受新位姿并重新进入最终接近。
      if (use_legacy_3099824_)
        final_approach_ = false;
      RCLCPP_DEBUG(get_logger(),
                   "[ctrl] event=final_goal_pose_update goal_id=%llu "
                   "old_goal=(%.2f,%.2f,%.2f) new_goal=(%.2f,%.2f,%.2f)",
                   static_cast<unsigned long long>(goal_id_),
                   final_goal_.x(), final_goal_.y(), final_goal_.z(),
                   goal.x(), goal.y(), goal.z());
    }
  }

  // 发布执行层兜底状态/恢复请求。
  //   latched=true：本次 fallback_request_id_ 对应的兜底刚锁存；
  //   latched=false：该请求已被一条匹配的恢复轨迹解除。
  void publishControllerFallback(bool latched)
  {
    if (!controller_fallback_pub_)
      return;
    scan_planner_msgs::msg::ControllerFallback msg;
    msg.recovery_id = fallback_request_id_;
    msg.traj_id = traj_id_;
    msg.latched = latched;
    msg.stamp = now();
    controller_fallback_pub_->publish(msg);
    RCLCPP_INFO(get_logger(),
                "[ctrl] event=controller_fallback latched=%d recovery_id=%llu traj_id=%lld",
                static_cast<int>(latched),
                static_cast<unsigned long long>(fallback_request_id_),
                static_cast<long long>(traj_id_));
  }

  // 发送一个“停下”的速度指令（可选同时原地转向）。
  // 发送一个“停下”指令（可选同时原地转向）
  void publishStop(double yaw_rate = 0.0)
  {
    // 默认所有速度都是 0
    geometry_msgs::msg::Twist cmd;
    // 需要的话填一个转向角速度
    cmd.angular.z = std::clamp(yaw_rate, -max_vyaw_, max_vyaw_);
    // 发布出去
    cmd_vel_pub_->publish(cmd);
  }

  // 把“我正在原地转向、请规划器暂停轨迹”这个信号发出去（true/false）。
  // 发布“冻结”信号（true=正在原地转向，请规划器暂停轨迹时钟）
  //   每个控制周期都发布，保证规划器持续收到当前冻结口径。
  void publishExecutionFrozen(bool frozen)
  {
    const bool changed = (execution_frozen_state_ != frozen);
    execution_frozen_state_ = frozen;
    if (changed)
    {
      RCLCPP_INFO(get_logger(), "[ctrl] event=execution_frozen frozen=%d",
                  static_cast<int>(frozen));
    }
    std_msgs::msg::Bool msg;
    msg.data = frozen;
    execution_frozen_pub_->publish(msg);
  }

  // 启动自检：冻结信号的订阅者数量。
  //   控制器是发布端，规划器是唯一订阅端。若规划器跑的是旧版本（订阅旧话题名）
  //   或压根没起，这里会一直是 0 —— 两端都不会报错，行为却退化成"原地转向时
  //   轨迹时钟照走"。每 5 s 查一次，连续 3 次为 0 才告警，避免启动时序误报。
  void checkExecutionLink()
  {
    const size_t subscribers =
        execution_frozen_pub_ ? execution_frozen_pub_->get_subscription_count() : 0;
    ++link_check_attempts_;
    if (subscribers > 0)
    {
      RCLCPP_INFO(get_logger(),
                  "[ctrl] event=link_check topic=planning/execution_frozen subscribers=%zu",
                  subscribers);
      if (startup_link_timer_)
        startup_link_timer_->cancel();
      return;
    }
    if (link_check_attempts_ >= 3)
    {
      RCLCPP_WARN(get_logger(),
                  "[ctrl] event=link_check topic=planning/execution_frozen subscribers=0 "
                  "action=warn hint=\"planner not running, or planner/controller build "
                  "mismatch (both nodes must come from the same build)\"");
      if (startup_link_timer_)
        startup_link_timer_->cancel();
    }
  }

  // 1 Hz 诊断快照：把连续变化的控制量发到
  //   closed_loop_controller/diagnostics（JSON, transient_local）。
  //   只读当前成员，不改变控制行为。
  void publishDiagnostics()
  {
    if (!diagnostics_pub_)
      return;

    const rclcpp::Time current = now();

    ControllerDiagnostic d;
    d.stamp = current.seconds();
    d.state = diag_state_;
    d.final_arrival_policy = final_arrival_policy_name_;
    d.traj_id = traj_id_;
    d.receive_traj = receive_traj_;
    d.have_odom = have_odom_;
    d.motion_enabled = motion_enabled_;
    d.paused = paused_;
    d.execution_frozen = execution_frozen_state_;
    d.traj_duration = traj_duration_;
    d.exec_time = exec_time_;
    d.t_proj = last_t_proj_;
    d.lead = last_lead_;
    d.pos_error = last_pos_error_;
    d.yaw_error = last_yaw_error_;
    d.desired_yaw = last_desired_yaw_;
    d.odom_yaw = odom_yaw_;
    d.cmd_vx = last_cmd_vx_;
    d.cmd_vy = last_cmd_vy_;
    d.cmd_wz = last_cmd_wz_;
    d.odom_speed = odom_speed_;
    d.runtime_speed_limit = runtime_speed_limit_;
    d.heading_error_threshold = heading_error_threshold_;
    d.goal_valid = goal_valid_;
    d.goal_id = goal_id_;
    d.traj_goal_id = traj_goal_id_;
    d.final_approach = final_approach_;
    d.final_target_locked = final_target_locked_;
    d.final_arrived = final_arrived_;
    d.final_segment = traj_is_final_;
    d.final_traj_complete =
        traj_is_final_ && traj_duration_ > 1e-6 &&
        exec_time_ >= traj_duration_ - 1e-3;
    d.goal_error = final_goal_error_;
    d.fallback_stop_latched = fallback_stop_latched_;
    d.fallback_remaining_length = fallback_last_remaining_length_;
    d.fallback_required_stop_distance = fallback_last_required_stop_distance_;
    d.fallback_speed_used = fallback_last_speed_used_;

    std_msgs::msg::String msg;
    msg.data = controllerDiagnosticsJson(d);
    diagnostics_pub_->publish(msg);
  }

  // 回调：收到规划器发来的新轨迹后，把它解析成 B 样条并保存，
  // 同时把“执行计时器”清零，表示要从这条新轨迹的起点重新开始跟踪。
  // 回调：收到规划器发来的新轨迹 → 解析并保存
  void bsplineCallback(const scan_planner_msgs::msg::Bspline::ConstSharedPtr msg)
  {
    // 基本合法性检查：控制点/节点/阶数都不能缺
    if (msg->pos_pts.empty() || msg->knots.empty() || msg->order <= 0)
    {
      // 不合法就忽略这条消息
      RCLCPP_WARN(get_logger(), "Ignoring invalid B-spline");
      return;
    }
    // 把消息里的控制点搬到 3×N 矩阵
    Eigen::MatrixXd points(3, msg->pos_pts.size());
    // 逐个控制点复制 xyz
    for (size_t i = 0; i < msg->pos_pts.size(); ++i)
      points.col(i) << msg->pos_pts[i].x, msg->pos_pts[i].y, msg->pos_pts[i].z;
    // 把节点向量也搬过来
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t i = 0; i < msg->knots.size(); ++i) knots(i) = msg->knots[i];
    // 用控制点+阶数构造 B 样条（时间间隔先随便给 0.1，下面用真实节点覆盖）
    if (!UniformBspline::isValidKnotVector(msg->pos_pts.size(), msg->order, knots))
    {
      RCLCPP_WARN(get_logger(),
                  "Ignoring B-spline with invalid knot vector (points=%zu order=%d knots=%zu)",
                  msg->pos_pts.size(), msg->order, msg->knots.size());
      return;
    }
    UniformBspline position(points, msg->order, 0.1);
    position.setLogger(get_logger());
    // 用消息里的真实节点向量替换
    position.setKnot(knots);

    // 兜底锁存期间只接受针对本次恢复请求新生成的正常行驶轨迹。
    //   这里的凭据只能是 recovery_id：
    //     - 同一最终目标下 goal_id 可以完全相同，无法证明轨迹是“急停后新生成的”；
    //     - 目标上下文可能晚于轨迹消息到达；
    //     - 固定起点距离既没有通用尺度，也会和规划器的参考起点/reuse/start_escape
    //       语义冲突。
    //   急停停车轨迹不带 recovery_id（为 0），因此不会单独解除锁存。
    if (fallback_stop_latched_ &&
        (msg->recovery_id == 0 || msg->recovery_id != fallback_request_id_))
    {
      RCLCPP_WARN(get_logger(),
                  "[ctrl] ignore B-spline while fallback latched: traj_id=%lld "
                  "recovery_id=%llu expected_recovery_id=%llu goal_id=%llu",
                  static_cast<long long>(msg->traj_id),
                  static_cast<unsigned long long>(msg->recovery_id),
                  static_cast<unsigned long long>(fallback_request_id_),
                  static_cast<unsigned long long>(msg->goal_id));
      return;
    }

    const bool resumed_from_fallback = fallback_stop_latched_;

    // 保存位置曲线和速度曲线
    traj_ = {position, position.getDerivative()};
    // 再求一次导得到加速度曲线，一起存起来
    traj_.push_back(traj_[1].getDerivative());
    // 记录这条轨迹的总时长
    traj_duration_ = traj_[0].getTimeSum();
    // 记录轨迹编号、目标上下文（用来区分是不是新轨迹、是不是当前目标下的轨迹）
    traj_id_ = msg->traj_id;
    traj_goal_id_ = msg->goal_id;
    // 把“已执行时间”清零 —— 从新轨迹的起点重新开始跟踪
    exec_time_ = 0.0;
    last_update_time_ = now();
    // 新轨迹代表新一轮执行：清掉上一条轨迹的最终到达锁存。
    //   （任务结束清理时 FSM 不再重发轨迹，因此这个锁存会一直保持到下一次真正有轨迹。）
    final_arrived_ = false;
    final_approach_ = false;
    final_goal_error_ = 0.0;
    fallback_stop_latched_ = false;
    fallback_last_remaining_length_ = 0.0;
    fallback_last_required_stop_distance_ = 0.0;
    fallback_last_speed_used_ = 0.0;
    traj_end_ = traj_[0].evaluateDeBoorT(traj_duration_);
    // 最终段标记由 FSM 给出；到达目标固定为这条最终轨迹的末端。
    //   到达判定不再使用会漂移的 FinalGoal 世界坐标，也不再需要目标位姿锁存。
    traj_is_final_ = msg->final_segment;
    arrival_target_ = traj_end_;
    rebuildTrajectoryArcData();
    // 标记“已经有轨迹可跟踪了”
    receive_traj_ = true;
    // 事件日志：每条新轨迹一条，便于和规划器的 traj_id/目标上下文对齐
    RCLCPP_INFO(get_logger(),
                "[ctrl] event=traj_received traj_id=%lld goal_id=%llu recovery_id=%llu "
                "duration=%.3fs final_segment=%d",
                static_cast<long long>(traj_id_),
                static_cast<unsigned long long>(traj_goal_id_),
                static_cast<unsigned long long>(msg->recovery_id), traj_duration_,
                static_cast<int>(traj_is_final_));
    if (resumed_from_fallback)
    {
      RCLCPP_INFO(get_logger(),
                  "[ctrl] event=fallback_stop_resume traj_id=%lld goal_id=%llu "
                  "recovery_id=%llu",
                  static_cast<long long>(traj_id_),
                  static_cast<unsigned long long>(traj_goal_id_),
                  static_cast<unsigned long long>(msg->recovery_id));
      publishControllerFallback(false);
    }
  }

  // 回调：收到里程计，记录我当前的真实位置和朝向（偏航角）。
  // 回调：收到里程计 → 记录真实位置和朝向
  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    // 当前位置
    odom_pos_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
    // 当前朝向（把四元数转成偏航角）
    odom_yaw_ = tf2::getYaw(msg->pose.pose.orientation);
    // 实测平面速度（供诊断使用）
    odom_speed_ = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
    // 标记“已收到里程计”
    have_odom_ = true;
  }

  // 【核心】每 10 毫秒执行一次：算出速度指令并发布。
  //   1. 从轨迹上取出“现在应该在哪”（pos_des）
  //   2. 用前瞻点算出“应该朝哪”（期望偏航角）
  //   3. 如果朝向差太多 → 先原地转向（并让规划器暂停轨迹）
  //   4. 否则 → 前馈速度 + 位置纠偏，转成底盘坐标系后发给 cmd_vel
  // 【核心】每 10ms 一次：算出并发布速度指令
  void cmdCallback()
  {
    // 每拍重置“本拍已算出”的诊断值；只有真正进入跟踪分支才会填入非零值。
    //   这些字段只供 1 Hz 诊断话题使用，不参与控制。
    last_t_proj_ = 0.0;
    last_lead_ = 0.0;
    last_pos_error_ = 0.0;
    last_yaw_error_ = 0.0;
    last_desired_yaw_ = odom_yaw_;
    last_cmd_vx_ = 0.0;
    last_cmd_vy_ = 0.0;
    last_cmd_wz_ = 0.0;

    // 外部未使能（未按 START / 按了 B）→ 发停车指令并让规划器冻结轨迹时钟
    if (!motion_enabled_)
    {
      diag_state_ = "motion_disabled";
      publishExecutionFrozen(true);
      last_update_time_ = now();
      publishStop();
      return;
    }
    // 还没轨迹、或还没里程计 → 什么都不做，只发一个“停”和“未冻结”
    if (!receive_traj_ || !have_odom_)
    {
      diag_state_ = "no_traj";
      publishExecutionFrozen(false);
      // 事件日志：2s 一次，足够定位“为什么不动”，又不会刷屏
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "[ctrl] event=no_traj receive_traj=%d have_odom=%d "
                           "motion_enabled=%d paused=%d",
                           static_cast<int>(receive_traj_), static_cast<int>(have_odom_),
                           static_cast<int>(motion_enabled_), static_cast<int>(paused_));
      // 发停车指令
      publishStop();
      return;
    }
    // 当前时间
    const auto current_time = now();
    // 外部暂停（/mission/control = pause）：只发 0、不跟踪任何轨迹，直到 resume
    if (paused_)
    {
      diag_state_ = "paused";
      publishExecutionFrozen(true);
      publishStop();
      last_update_time_ = current_time;
      return;
    }
    // 已确认最终到达：锁存零输出，直到收到新轨迹。
    //   不能在这里因目标失效/任务清理而解除锁存，否则任务结束后会重新跟踪旧轨迹。
    if (final_arrived_)
    {
      diag_state_ = "final_arrived";
      publishExecutionFrozen(false);
      publishStop();
      last_update_time_ = current_time;
      return;
    }
    // 非最终局部轨迹的后继缺失兜底已触发：保持零速输出，直到收到一条带本次
    // recovery_id 的正常恢复轨迹（回调里解除锁存）。不能继续跟踪旧轨迹。
    if (fallback_stop_latched_)
    {
      diag_state_ = "fallback_stop";
      publishExecutionFrozen(false);
      publishStop();
      last_update_time_ = current_time;
      return;
    }

    // 距上次计算过了多久
    double dt = (current_time - last_update_time_).seconds();
    // 时间差异常（时钟跳变/卡顿）→ 当作 0，不推进
    if (dt < 0.0 || dt > 0.2) dt = 0.0;
    // 本次要看轨迹上的哪一时刻
    const double t_eval = std::min(exec_time_, traj_duration_);
    // 该时刻轨迹上应该在的位置
    Eigen::Vector3d pos_des = traj_[0].evaluateDeBoorT(t_eval);
    // 朝向误差 = 期望朝向 - 当前朝向
    const double desired_yaw = estimateDesiredYaw(t_eval, pos_des);
    const double yaw_error = normalizeAngle(desired_yaw - odom_yaw_);
    // 本拍诊断值：即使进入原地转向分支也保留，便于解释“为什么没前进”
    last_yaw_error_ = yaw_error;
    last_desired_yaw_ = desired_yaw;
    last_pos_error_ = (pos_des - odom_pos_).head<2>().norm();
    // 用比例控制算出转向角速度，并夹在允许范围内
    const double yaw_command = std::clamp(kp_yaw_ * yaw_error, -max_vyaw_, max_vyaw_);

    // 最终接近判定：
    //   - 最终目标有效；
    //   - 机器人已经在最终目标附近，或者当前轨迹末端就在最终目标附近。
    // 进入最终接近后，航向保护只保留转向分量，不再阻断平移与停车流程。
    const double goal_distance = goal_valid_
        ? (final_goal_ - odom_pos_).head<2>().norm() : 0.0;
    const double traj_end_to_goal = goal_valid_
        ? (traj_end_ - final_goal_).head<2>().norm() : std::numeric_limits<double>::infinity();
    const double arrival_distance = (arrival_target_ - odom_pos_).head<2>().norm();
    final_goal_error_ = use_legacy_3099824_
        ? goal_distance
        : (traj_is_final_ ? arrival_distance : goal_distance);
    if (use_legacy_3099824_)
    {
      // 3099824 判据：最终接近由到最终目标/轨迹末端到最终目标的距离决定，
      //   不依赖 final_segment 标记；首次进入最终接近时锁存当前 FinalGoal。
      final_approach_ = goal_valid_ &&
          (goal_distance <= final_approach_radius_ ||
           traj_end_to_goal <= finish_dist_);
      if (final_approach_ && !final_target_locked_)
      {
        final_target_locked_ = true;
        final_target_goal_id_ = goal_id_;
        RCLCPP_DEBUG(get_logger(),
                     "[ctrl] event=final_target_locked policy=%s goal_id=%llu "
                     "goal=(%.2f,%.2f,%.2f)",
                     final_arrival_policy_name_.c_str(),
                     static_cast<unsigned long long>(goal_id_),
                     final_goal_.x(), final_goal_.y(), final_goal_.z());
      }
    }
    else
    {
      // current 判据：final_segment 轨迹直接进入最终接近；普通轨迹保留按距离
      //   的最终接近提示，用于绕过航向硬阻塞/避免执行层兜底抢占。
      final_approach_ = goal_valid_ &&
          (traj_is_final_ || goal_distance <= final_approach_radius_ ||
           traj_end_to_goal <= finish_dist_);
    }

    // 朝向差太多 → 非最终阶段仍然先原地转向，不要往前走；
    //   最终阶段禁止这里提前 return，让控制器可以忽略朝向完成到达/停车。
    if (!final_approach_ && std::abs(yaw_error) > heading_error_threshold_)
    {
      diag_state_ = "heading_freeze";
      // 告诉规划器“我在转向，先暂停轨迹时钟”
      publishExecutionFrozen(true);
      // 只发转向、不前进
      last_cmd_wz_ = yaw_command;
      publishStop(yaw_command);
      // 记住这次的时间（注意：exec_time_ 不推进）
      last_update_time_ = current_time;
      return;
    }

    // 允许推进轨迹（包括最终阶段；最终阶段不再被航向误差冻结时钟）
    diag_state_ = final_approach_ ? "final_approach" : "track";
    publishExecutionFrozen(false);
    // 【P3】参考时刻跟随实际进度：最多只超前实测投影 time_lead_ 秒
    const double t_proj = projectOntoTrajClamped(odom_pos_, exec_time_);
    exec_time_ = std::min(traj_duration_, std::min(exec_time_ + dt, t_proj + time_lead_));
    // 记住这次时间，供下一轮计算 dt（此时 exec_time_ 已经推进）
    last_update_time_ = current_time;
    last_t_proj_ = t_proj;
    last_lead_ = exec_time_ - t_proj;

    // 执行层兜底：尚未进入 final_approach，且未收到替换轨迹时，
    // 用剩余弧长与实际/剩余最大速度判断是否已经到达必须制动的截止点。
    //   - 不要求所有正常轨迹末端零速，也不依赖规划器及时报告失败；
    //   - 只要控制器已进入当前最终目标的 final_approach（机器人或轨迹末端进入最终
    //     接近区），就把该段交给既有最终接近/到点逻辑，兜底不得抢占。不能只按轨迹
    //     末端或 B-spline.goal_id 判定：最终接近阶段可能收到目标上下文迟滞或末端
    //     与最终目标并不完全重合的轨迹；最终是否到达只由 GoalArrival 确认；
    //   - 一旦触发就锁存零输出，并发布 recovery_id；直到收到带同编号的正常
    //     恢复轨迹才解除（急停停车轨迹/旧轨迹不带编号，不能误恢复）。
    {
      const bool is_final_goal_segment =
          use_legacy_3099824_ ? final_approach_ : (final_approach_ || traj_is_final_);
      fallback_last_remaining_length_ = 0.0;
      fallback_last_required_stop_distance_ = 0.0;
      fallback_last_speed_used_ = 0.0;
      if (fallback_stop_enabled_ && !is_final_goal_segment)
      {
        const double remaining_length = remainingTrajectoryLength(t_proj);
        const double remaining_vmax = remainingTrajectoryMaxSpeed(t_proj);
        const double speed_used = std::max(odom_speed_, remaining_vmax);
        const double required_stop_distance =
            speed_used * fallback_stop_latency_ +
            (speed_used * speed_used) / (2.0 * fallback_stop_decel_) +
            fallback_stop_margin_;
        fallback_last_remaining_length_ = remaining_length;
        fallback_last_required_stop_distance_ = required_stop_distance;
        fallback_last_speed_used_ = speed_used;
        if (remaining_length <= required_stop_distance)
        {
          fallback_stop_latched_ = true;
          diag_state_ = "fallback_stop";
          RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 1000,
              "[ctrl] event=fallback_stop traj_id=%lld goal_id=%llu traj_goal_id=%llu "
              "remaining=%.3fm stop_dist=%.3fm v_used=%.3f recovery_id=%llu",
              static_cast<long long>(traj_id_),
              static_cast<unsigned long long>(goal_id_),
              static_cast<unsigned long long>(traj_goal_id_),
              remaining_length, required_stop_distance, speed_used,
              static_cast<unsigned long long>(fallback_request_id_ + 1));
          // 先递增再发布：请求编号必须唯一且不能为 0。
          ++fallback_request_id_;
          publishControllerFallback(true);
          publishExecutionFrozen(false);
          publishStop();
          return;
        }
      }
    }

    // 用推进后的时刻重新取目标位置
    pos_des = traj_[0].evaluateDeBoorT(exec_time_);
    // 轨迹前馈速度（直接取轨迹的一阶导）
    Eigen::Vector3d vel_des = traj_[1].evaluateDeBoorT(exec_time_);
    // 最终段执行完成且目标上下文匹配时，位置闭环直接指向固定的最终轨迹末端；
    //   最终段未完成前不提前停车（即使已经进入 finish_dist）。
    const bool final_trajectory_complete =
        traj_is_final_ && exec_time_ >= traj_duration_ - 1e-3;
    const bool final_arrival_eligible =
        traj_is_final_ && goal_valid_ && goal_id_ == traj_goal_id_ &&
        final_trajectory_complete;
    if (use_legacy_3099824_)
    {
      // legacy_3099824 的轨迹结束兜底：轨迹时钟已到末尾但还没进入最终目标容差时，
      //   位置目标改为锁存的最终目标，由最后一段位置闭环收敛。
      if (final_approach_ && exec_time_ >= traj_duration_ &&
          goal_distance > finish_dist_)
      {
        pos_des = final_goal_;
        vel_des.setZero();
      }
    }
    else if (final_arrival_eligible)
    {
      pos_des = arrival_target_;
      vel_des.setZero();
    }
    // 位置误差 = 应该在的位置 - 实际位置
    const Eigen::Vector2d pos_error(pos_des.x() - odom_pos_.x(), pos_des.y() - odom_pos_.y());
    last_pos_error_ = pos_error.norm();

    // 运行时限速：规划器把 speed_limit 降下来时，这里同步收窄 vx 上限；
    //   max_vyaw 不缩放（转向能力与线速度解耦）。
    const double vx_limit =
        runtime_speed_limit_ > 0.0 ? std::min(max_vx_, runtime_speed_limit_) : max_vx_;
    const double vy_limit = max_vy_;

    // 期望世界系速度 = 前馈速度 + 位置误差的比例修正
    const Eigen::Vector2d vel_world = clampNorm(
        Eigen::Vector2d(vel_des.x(), vel_des.y()) + kp_pos_ * pos_error,
        // 整体限速，避免修正量过大
        std::max(vx_limit, vy_limit));
    // 下面把世界系速度旋转到机器人自身坐标系（底盘指令用的是机体系）
    const double c = std::cos(odom_yaw_);
    const double s = std::sin(odom_yaw_);
    // 组装最终的速度指令
    geometry_msgs::msg::Twist command;
    // 机体系前进速度
    command.linear.x = std::clamp(c * vel_world.x() + s * vel_world.y(), -vx_limit, vx_limit);
    // 机体系横移速度
    command.linear.y = std::clamp(-s * vel_world.x() + c * vel_world.y(), -vy_limit, vy_limit);
    // 转向角速度
    command.angular.z = yaw_command;

    if (use_legacy_3099824_)
    {
      // 3099824 到点判据（按本分支要求修改）：
      //   机器人距最终目标进入 finish_dist 后立即停车并发布 GoalArrival。
      //   不再检查 odom 速度阈值，也不再要求连续保持时间；
      //   不要求最终段轨迹执行完成，也不使用 final_segment 标记。
      if (final_approach_)
      {
        if (goal_distance < finish_dist_)
        {
          command = geometry_msgs::msg::Twist();
          final_arrived_ = true;
          diag_state_ = "final_arrived";
          publishGoalArrived();
        }
        else
        {
          diag_state_ = "final_approach";
        }
      }
      else if (exec_time_ >= traj_duration_ && pos_error.norm() < finish_dist_)
      {
        // 非最终接近阶段的轨迹末端停车行为沿用 3099824。
        command = geometry_msgs::msg::Twist();
        diag_state_ = "finish_stop";
      }
    }
    else if (traj_is_final_)
    {
      // current：最终到达必须同时满足：最终段轨迹已执行完成、目标上下文匹配、
      //   机器人位于该轨迹末端 finish_dist 内。满足后立即发 GoalArrival，
      //   不再要求连续零指令保持时间。
      if (final_arrival_eligible && arrival_distance <= finish_dist_)
      {
        command = geometry_msgs::msg::Twist();
        final_arrived_ = true;
        diag_state_ = "final_arrived";
        publishGoalArrived();
      }
      else if (final_trajectory_complete)
      {
        diag_state_ = "final_approach";
      }
    }
    else
    {
      // 非最终阶段保留原有的局部轨迹末端停车行为（是否成为任务到点由 FSM/确认协议决定）。
      if (exec_time_ >= traj_duration_ && pos_error.norm() < finish_dist_)
      {
        // 发全 0 指令 → 停住
        command = geometry_msgs::msg::Twist();
        diag_state_ = "finish_stop";
      }
    }
    // 记录本拍最终下发的速度（诊断话题用）
    last_cmd_vx_ = command.linear.x;
    last_cmd_vy_ = command.linear.y;
    last_cmd_wz_ = command.angular.z;
    // 1 Hz 诊断（纯观测）：exec_time 与"实测位置在轨迹上的投影"的差 = 参考超前量
    {
      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000,
                           "[ctl-clock] exec_time=%.2f t_proj=%.2f lead=%.2f dur=%.2f pos_err=%.2f traj_id=%lld",
                           exec_time_, t_proj, exec_time_ - t_proj, traj_duration_,
                           pos_error.norm(), static_cast<long long>(traj_id_));
    }

    // 发布速度指令
    cmd_vel_pub_->publish(command);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr execution_frozen_pub_;
  // 最终目标上下文入口与最终到达确认出口
  rclcpp::Subscription<scan_planner_msgs::msg::FinalGoal>::SharedPtr final_goal_sub_;
  rclcpp::Publisher<scan_planner_msgs::msg::GoalArrival>::SharedPtr goal_arrived_pub_;
  // 执行层兜底→FSM 的恢复请求发布器与本次请求编号。
  rclcpp::Publisher<scan_planner_msgs::msg::ControllerFallback>::SharedPtr controller_fallback_pub_;
  // 1 Hz 诊断话题（JSON）
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  std::string diag_state_{"init"};
  double last_t_proj_{0.0};
  double last_lead_{0.0};
  double last_pos_error_{0.0};
  double last_yaw_error_{0.0};
  double last_desired_yaw_{0.0};
  double last_cmd_vx_{0.0};
  double last_cmd_vy_{0.0};
  double last_cmd_wz_{0.0};
  rclcpp::Subscription<scan_planner_msgs::msg::Bspline>::SharedPtr bspline_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_control_sub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
  // 启动自检（冻结信号的订阅者数量）
  rclcpp::TimerBase::SharedPtr startup_link_timer_;
  int link_check_attempts_{0};
  bool receive_traj_{false};
  bool motion_enabled_{false};
  bool motion_enabled_default_{false};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motion_enabled_sub_;
  bool have_odom_{false};
  bool paused_{false};
  std::vector<UniformBspline> traj_;
  double traj_duration_{0.0};
  std::int64_t traj_id_{0};
  std::uint64_t traj_goal_id_{0};
  Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()};
  double odom_yaw_{0.0};
  double exec_time_{0.0};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  double time_forward_, heading_error_threshold_, kp_pos_, kp_yaw_;
  double max_vx_, max_vy_, max_vyaw_, finish_dist_;
  double final_approach_radius_{1.0};
  // 到点判据选择：current 或 legacy_3099824。
  std::string final_arrival_policy_name_{"current"};
  bool use_legacy_3099824_{false};
  // 最终目标上下文与最终到达状态
  bool goal_valid_{false};
  std::uint64_t goal_id_{0};
  Eigen::Vector3d final_goal_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d traj_end_{Eigen::Vector3d::Zero()};
  // current 模式下最终到达目标固定为最终段轨迹末端；
  // legacy_3099824 模式仍以最终目标为基准并锁存其位姿。
  Eigen::Vector3d arrival_target_{Eigen::Vector3d::Zero()};
  bool traj_is_final_{false};
  bool final_approach_{false};
  bool final_arrived_{false};
  bool final_target_locked_{false};
  std::uint64_t final_target_goal_id_{0};
  double final_goal_error_{0.0};
  // 运行时限速（0 = 未收到，沿用配置上限）；由 planning/speed_limit 更新。
  double runtime_speed_limit_{0.0};
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_limit_sub_;
  double time_lead_{0.2};
  // “没有后继轨迹”执行层兜底：正常轨迹末端不强制零速；只有非最终目标段
  // 在安全截止点仍未被替换时，才锁存零输出。
  bool fallback_stop_enabled_{true};
  bool fallback_stop_latched_{false};
  std::uint64_t fallback_request_id_{0};
  double fallback_stop_decel_{1.5};
  double fallback_stop_latency_{0.2};
  double fallback_stop_margin_{0.1};
  double fallback_last_remaining_length_{0.0};
  double fallback_last_required_stop_distance_{0.0};
  double fallback_last_speed_used_{0.0};
  // 当前轨迹弧长/剩余最大速度缓存（收到轨迹时一次性生成）。
  std::vector<double> traj_arc_t_;
  std::vector<double> traj_arc_s_;
  std::vector<double> traj_arc_vmax_suffix_;
  double traj_arc_total_length_{0.0};
  // 最近一次发布的冻结状态，只用于日志与诊断；每个控制周期都会重新发布。
  bool execution_frozen_state_{false};
  double odom_speed_{0.0};
};
}  // namespace scan_planner

// 程序入口：初始化 ROS，创建控制器节点并一直运行。
// 程序入口：初始化 ROS 并一直运行
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scan_planner::ClosedLoopController>());
  rclcpp::shutdown();
  return 0;
}
