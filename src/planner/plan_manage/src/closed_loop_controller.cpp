// ============================================================================
// 文件：src/planner/plan_manage/src/closed_loop_controller.cpp
//
// 【这个文件是干什么的】
//   “闭环控制器”。它是规划器和机器人之间的“司机”：
//   订阅规划器算出的轨迹，每 10 毫秒算一次速度指令 cmd_vel 发给底盘。
//   之所以叫“闭环”，是因为它一边看轨迹、一边用真实位置纠偏。
//
// 【它订阅/发布什么】
//   订阅 planning/bspline  —— 规划器给的轨迹
//   订阅 body_pose         —— 我现在真实的位置（用于纠偏）
//   发布 cmd_vel           —— 速度指令（前进/横移/转向）
//   发布 planning/execution_frozen —— 告诉规划器“我在原地转向，先暂停轨迹”
// ============================================================================
#include <algorithm>
#include <limits>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <scan_planner_msgs/msg/bspline.hpp>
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
    // 到终点多近就算“到达”，可以停下
    finish_dist_ = declare_parameter<double>("finish_dist", 0.15);
    // 参考时刻最多超前实测进度多少秒（0 表示不跟随）
    time_lead_ = declare_parameter<double>("time_lead", 0.2);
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
                "max_vyaw=%.2f time_forward=%.2f time_lead=%.2f diag_period=1.0s",
                heading_error_threshold_, max_vx_, max_vy_, max_vyaw_,
                time_forward_, time_lead_);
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
    // 保存位置曲线和速度曲线
    traj_ = {position, position.getDerivative()};
    // 再求一次导得到加速度曲线，一起存起来
    traj_.push_back(traj_[1].getDerivative());
    // 记录这条轨迹的总时长
    traj_duration_ = traj_[0].getTimeSum();
    // 记录轨迹编号（用来区分是不是新轨迹）
    traj_id_ = msg->traj_id;
    // 把“已执行时间”清零 —— 从新轨迹的起点重新开始跟踪
    exec_time_ = 0.0;
    last_update_time_ = now();
    // 标记“已经有轨迹可跟踪了”
    receive_traj_ = true;
    // 事件日志：每条新轨迹一条，便于和规划器的 traj_id 对齐
    RCLCPP_INFO(get_logger(),
                "[ctrl] event=traj_received traj_id=%lld duration=%.3fs",
                static_cast<long long>(traj_id_), traj_duration_);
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
    // 朝向差太多 → 先原地转向，不要往前走；只要误差未收敛就持续冻结轨迹时钟。
    if (std::abs(yaw_error) > heading_error_threshold_)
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

    // 朝向已对齐 → 允许推进轨迹
    diag_state_ = "track";
    publishExecutionFrozen(false);
    // 【P3】参考时刻跟随实际进度：最多只超前实测投影 time_lead_ 秒
    const double t_proj = projectOntoTrajClamped(odom_pos_, exec_time_);
    exec_time_ = std::min(traj_duration_, std::min(exec_time_ + dt, t_proj + time_lead_));
    // 记住这次时间，供下一轮计算 dt（此时 exec_time_ 已经推进）
    last_update_time_ = current_time;
    last_t_proj_ = t_proj;
    last_lead_ = exec_time_ - t_proj;
    // 用推进后的时刻重新取目标位置
    pos_des = traj_[0].evaluateDeBoorT(exec_time_);
    // 轨迹在前馈速度（直接取轨迹的一阶导）
    const Eigen::Vector3d vel_des = traj_[1].evaluateDeBoorT(exec_time_);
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
    // 轨迹已走完，且已经很靠近终点
    if (exec_time_ >= traj_duration_ && pos_error.norm() < finish_dist_)
    {
      // 发全 0 指令 → 停住
      command = geometry_msgs::msg::Twist();
      diag_state_ = "finish_stop";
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
  Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()};
  double odom_yaw_{0.0};
  double exec_time_{0.0};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  double time_forward_, heading_error_threshold_, kp_pos_, kp_yaw_;
  double max_vx_, max_vy_, max_vyaw_, finish_dist_;
  // 运行时限速（0 = 未收到，沿用配置上限）；由 planning/speed_limit 更新。
  double runtime_speed_limit_{0.0};
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_limit_sub_;
  double time_lead_{0.2};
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
