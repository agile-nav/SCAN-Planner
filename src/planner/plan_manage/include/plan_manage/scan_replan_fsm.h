// ============================================================================
// 文件：include/plan_manage/scan_replan_fsm.h
//
// 【这个文件是干什么的】
//   定义“状态机”类 SCANReplanFSM。状态机 = 程序的大脑：
//   它不停判断“我现在处于哪个阶段”，然后做那个阶段该做的事。
//
// 【六个阶段（状态）怎么流转】
//   INIT          启动后等待，直到收到“里程计”和“目标点”
//        ↓
//   WAIT_TARGET   等着用户/程序给一个目标点
//        ↓
//   GEN_NEW_TRAJ  第一次生成一条新轨迹
//        ↓
//   EXEC_TRAJ     正在沿轨迹走；每走一小段就检查要不要重新规划
//        ↓ ↑
//   REPLAN_TRAJ   重新规划（比如偏离了、前面有障碍了）
//        ↓
//   EMERGENCY_STOP 紧急停止（前面有障碍、来不及重规划时）
//
// 【两个定时器（心脏跳动）】
//   exec_timer_   每 10 毫秒跳一次 → execFSMCallback()，驱动状态机
//   safety_timer_ 每 50 毫秒跳一次 → checkCollisionCallback()，检查碰撞
//
// 【三种“目标怎么来”的模式 NAVI_MODE】
//   1 在 RViz 里用鼠标点一个目标点
//   2 用参数文件里预先写好的航点序列
//   3 订阅外部给的一条全局路径
//
// 【阅读提醒】
//   本文件只是“声明”，所有函数实现都在 src/scan_replan_fsm.cpp，
//   两边函数名一一对应。
// ============================================================================
#ifndef _SCAN_REPLAN_FSM_H_
#define _SCAN_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <deque>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <plan_env/replan_failure.h>
#include <plan_manage/task_status.h>
#include <scan_planner_msgs/msg/bspline.hpp>
#include <scan_planner_msgs/msg/data_disp.hpp>
#include <scan_planner_msgs/msg/final_goal.hpp>
#include <scan_planner_msgs/msg/goal_arrival.hpp>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>

using std::vector;

namespace scan_planner
{
  // FSM 内部状态切换的结构化原因。
  //   与日志文本解耦：日志字符串只用于诊断，不能参与状态/任务判断。
  //   任务状态上报依据任务事件，FSM 转换原因用于稳定相位确认、日志和后续扩展。
  enum class FsmTransitionCause
  {
    Startup,          // 初始化完成，开始等待目标
    TargetStart,      // 新目标/新路径被正式接管
    InternalProgress, // 规划/执行阶段内部推进
    Pause,            // 外部 /mission/control=pause
    Resume,           // 外部 /mission/control=resume 及恢复后的后续转换
    CancelStart,      // 外部 cancel 开始清理
    CancelDone,       // cancel 清理完成，回到等待目标
    GoalDone,         // 正常到达并完成清理
    FailureDone,      // 任务失败并完成清理
    WaitRebuild,      // 任务仍在，等待目标/轨迹重建
    SafetyEnter,      // 安全/内存/兜底原因进入急停
    SafetyRecover,    // 从急停或安全状态恢复
    Fatal             // 致命错误后的收尾转换
  };

  class SCANReplanFSM
  {

  private:
    // 单测访问私有初值状态；不参与生产逻辑。
    friend class SCANReplanFSMTestAccess;

    // 状态机的六个状态（下面各自的中文含义见上）
    // enum = 枚举：把一组有名字的整数常量放在一起。
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      // 刚启动：等里程计和触发信号
      INIT,
      // 等待目标点
      WAIT_TARGET,
      // 生成一条全新的轨迹
      GEN_NEW_TRAJ,
      // 重新规划（在已有轨迹基础上重算）
      REPLAN_TRAJ,
      // 正在沿轨迹执行
      EXEC_TRAJ,
      // 紧急停止
      EMERGENCY_STOP
    };
    // 三种“目标来源”模式。= 1/2/3 与参数 fsm.navi_mode 对应。

    enum NAVI_MODE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFERENCE_PATH = 3,
    };

    // 控制器到达确认等待：任一时刻最多只有一个。
    //   FINAL_ACK    = 最终局部轨迹已发出，等待控制器最终到点确认；
    //   CLOSE_CONFIRM = 机器人已在最终目标附近、没有新的最终段轨迹，等待最终确认。
    // 等待绑定目标代次/目标位姿/轨迹 id/期望执行状态；任一上下文变化即结束。
    enum class ArrivalWaitKind
    {
      NONE,
      FINAL_ACK,
      CLOSE_CONFIRM,
    };
    struct ArrivalWait
    {
      ArrivalWaitKind kind{ArrivalWaitKind::NONE};
      uint64_t goal_id{0};
      int64_t traj_id{-1};
      Eigen::Vector3d goal{Eigen::Vector3d::Zero()};
      FSM_EXEC_STATE expected_state{INIT};
    };

    // ---------- 规划用的工具对象 ----------
    /* planning utils */
    SCANPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    scan_planner_msgs::msg::DataDisp data_disp_;

    // ---------- 参数（从 YAML 文件读进来） ----------
    /* parameters */
    int navi_mode_; // 1 manual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    std::vector<Eigen::Vector3d> preset_waypoints_;
    int waypoint_num_;
    double planning_horizon_;
    double emergency_time_;
    double rviz_goal_height_;
    double self_inflation_z_up_, self_inflation_z_down_;
    double self_double_cylinder_radius_, self_double_cylinder_offset_;
    double body_height_;
    std::string self_inflation_frame_id_;
    std::string reference_frame_id_;
    double reference_tf_max_age_{0.3}, reference_tf_grace_{0.5};
    // TF 跳变阈值拆成水平(xy)/垂直(z)/偏航：楼梯 z 修正不应按水平阈值判。
    double reference_tf_jump_horizontal_{0.5};
    double reference_tf_jump_vertical_{1.0};
    double reference_tf_jump_yaw_{30.0 * 3.14159265358979323846 / 180.0};

    // 运行时限速：启动时由 fsm.speed_limit 设置，运行时由外部话题
    // /local_planner/set_speed_limit 下调。
    //   <=0 表示尚未初始化（仅启动前短暂存在）。
    double current_speed_limit_{-1.0};
    // 限速变化后，主循环在安全的 EXEC_TRAJ 状态下触发一次重规划。
    bool speed_replan_pending_{false};

    // ---------- 运行状态(running/goal_reached)判定参数 ----------
    // resume 时机器人已在锁存目标附近的快速保持阈值(米)。
    //   仅用于选择"发停车轨迹并等控制器确认"，不是任务到点判据。
    double resume_goal_tol_{0.20};
    // 轨迹时钟最多超前实际投影进度多少秒（<=0 关闭，P4）
    double traj_clock_max_lead_{0.3};
    // 【快速验证】local_planner 式反应模式：碰撞回调内当场尝试规划。
    bool reactive_mode_{false};
    // 防止安全回调与主循环重入同一轮规划
    bool reactive_plan_guard_{false};
    // 收尾时是否发一条“停在原地”轨迹让控制器刹停（P1）
    bool stop_traj_on_finish_{true};
    // 急停最长持续时间(秒)：超过后按 EMERGENCY_EXIT 结束任务（<=0 关闭）。
    //   覆盖 fail_safe=false 的碰撞急停、以及 TF 跳变后重规划失败且没有新路径的急停，
    //   避免任务永远停在 running + problem。
    double emergency_stop_timeout_{30.0};
    // FSM 侧的后继缺失兜底：非最终阶段，剩余轨迹弧长不足安全停车距离时直接急停。
    double fallback_stop_decel_{1.5};
    double fallback_stop_latency_{0.2};
    double fallback_stop_margin_{0.1};
    // 最终接近豁免参数（与控制器最终接近使用同一组数值）。
    double fallback_stop_final_approach_radius_{1.0};
    double fallback_stop_finish_dist_{0.1};
    rclcpp::Time emergency_stop_since_{0, 0, RCL_ROS_TIME};
    // 心跳频率(Hz)：周期性重发当前状态；0 表示关闭
    double status_heartbeat_hz_{1.0};
    // 判定"目标变了"的位置阈值(米)：新目标点与上一次相差超过它才算新目标
    double status_goal_change_eps_{0.05};

    // ---------- 运行时数据（程序自己维护的状态） ----------
    /* planning data */
    bool trigger_{false}, have_target_{false}, have_odom_{false}, have_new_target_{false};
    bool preset_started_{false};
    bool rviz_height_ready_{false};
    bool execution_frozen_{false};
    // 外部使能（/motion_enabled）：仅 FSM 订阅。false 时由 FSM 下发静止轨迹并门控；
    //   保留任务上下文与任务状态，true 时处理缓存目标或从当前 odom 重新规划。
    bool motion_enabled_{false};
    // 无外部使能时的初始值：默认 false，等待外部发布 true；仿真由 launch 置 true
    bool motion_enabled_default_{false};
    // 重规划起点脱困：起点落在膨胀层里时，沿"起点→局部目标"方向最多前推这么多米
    double start_escape_max_offset_{1.0};
    // [replan-geom] 节流(ms)；0=不节流
    int diag_throttle_ms_{200};
    // 外部 /global_path 构建阶段计时日志开关（仅观测，不改变规划行为）。
    // 打开后每次真正执行全局轨迹构建的 pathCallback 打印一条 path_timing 日志。
    bool global_path_timing_enable_{false};
    // P17a：碰撞检查跳过起点附近这段(秒)
    double collision_skip_from_start_{0.0};
    // 诊断：每次重规划关联号；diag_verbose 控制成功/逐迭代日志（默认关）
    uint64_t replan_rid_{0};
    bool diag_verbose_{false};
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr diag_param_cb_;
    // ---------- 运行统计（health / 诊断话题 / 退出摘要） ----------
    uint64_t replan_total_{0}, replan_ok_{0};
    std::array<uint64_t, static_cast<size_t>(ReplanFailure::UNKNOWN) + 1> failure_counts_{};
    uint64_t degrade_count_{0};
    double plan_ms_last_{0.0}, plan_ms_sum_{0.0}, plan_ms_max_{0.0};
    uint64_t plan_ms_n_{0};
    std::deque<double> plan_ms_window_;
    rclcpp::Time start_wall_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_health_log_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_diag_pub_time_{0, 0, RCL_ROS_TIME};
    bool enable_fail_safe_{true}, need_hover_stop_{false};
    // FSM 自行触发的兜底急停：停稳后即使 fail_safe=false 也要重试规划；
    // 在生成新的正常局部轨迹前，从当前真机位姿重新展开并禁止复用旧/急停轨迹。
    bool fallback_stop_recovery_{false};
    // 当前局部轨迹是否是任务最终段（FSM 发布时记录，用于兜底判定豁免）。
    bool current_traj_is_final_segment_{false};
    // 兜底判定用的局部轨迹弧长/速度缓存（按 traj_id 重建）。
    std::vector<double> fallback_arc_t_;
    std::vector<double> fallback_arc_s_;
    std::vector<double> fallback_arc_vmax_suffix_;
    double fallback_arc_total_length_{0.0};
    int fallback_arc_traj_id_{-1};
    // 重规划分配失败（std::bad_alloc）后置位；下一次收尾统一转 EMERGENCY_STOP，
    // 避免异常继续向外传播导致节点退出。
    bool memory_error_latched_{false};
    FSM_EXEC_STATE exec_state_{INIT};
    // 当前这轮局部轨迹规划上下文是否已经消耗过 guide 首次尝试。
    //   只在开始新的局部规划上下文时复位；同状态通知/失败重试不得改变它。
    bool guide_attempted_for_current_reference_{false};
    // 连续规划失败计数：达到上限后进入急停，等待新目标/恢复。
    int replan_fail_count_{0};
    int max_replan_fail_count_{1000};
    rclcpp::Time last_freeze_update_time_{0, 0, RCL_ROS_TIME};

    Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()}, odom_vel_{Eigen::Vector3d::Zero()},
        odom_acc_{Eigen::Vector3d::Zero()}; // odometry state（速度和加速度为 world 系）
    // 世界系 odom 速度差分 + 一阶低通得到的加速度估计（供 mode3 起点状态使用）。
    bool have_last_odom_for_acc_{false};
    rclcpp::Time last_odom_acc_time_{0, 0, RCL_ROS_TIME};
    Eigen::Vector3d last_odom_vel_for_acc_{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond odom_orient_{Eigen::Quaterniond::Identity()};

    Eigen::Vector3d init_pt_{Eigen::Vector3d::Zero()}, start_pt_{Eigen::Vector3d::Zero()},
        start_vel_{Eigen::Vector3d::Zero()}, start_acc_{Eigen::Vector3d::Zero()},
        start_yaw_{Eigen::Vector3d::Zero()}; // start state
    Eigen::Vector3d end_pt_{Eigen::Vector3d::Zero()};                        // goal state
    Eigen::Vector3d end_vel_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d local_target_pt_{Eigen::Vector3d::Zero()},
        local_target_vel_{Eigen::Vector3d::Zero()};                     // local target state
    // 本轮局部目标是否就是全局轨迹末端（此时"靠近目标"是合法到达，
    // 不受"替代点不能贴着机器人"的最小距离约束；见 getLocalTarget/targetFarEnough）
    bool local_target_is_traj_end_{false};
    Eigen::Vector3d reference_end_pt_{Eigen::Vector3d::Zero()};
    Eigen::Isometry3d planning_reference_to_world_{Eigen::Isometry3d::Identity()};
    // 上一 tick 的 map→world 变换；用于“逐 tick”跳变检测。
    //   规划成功时会刷新为本次规划用的 TF（最多相差一个规划耗时）。
    Eigen::Isometry3d last_reference_to_world_{Eigen::Isometry3d::Identity()};
    bool have_last_reference_transform_{false};
    bool reference_tf_stop_{false};
    // 本 tick 内"参考 TF 是否可用"（monitorReferenceTransform 统一查询并缓存）。
    //   规划器是单线程执行器：同一 tick 内重复 lookupTransform 会挤占 /tf
    //   订阅回调的时间片，导致 TF 消息处理滞后甚至丢失。
    bool reference_tf_available_{false};
    // 进入 TF 急停的时刻（用于"坡道微漂导致永远停着"的兜底恢复）
    rclcpp::Time reference_tf_stop_since_{0, 0, RCL_ROS_TIME};
    // TF 跳变后，下一次 REPLAN 从实测里程计状态起算（一次性标志）。
    //   从实测位姿重新规划。
    bool tf_jump_replan_pending_{false};
    // 安全监控请求：检测与规划分离，主循环统一消费。
    bool safety_stop_requested_{false};
    bool safety_replan_requested_{false};
    ReplanFailure safety_stop_reason_{ReplanFailure::NONE};
    rclcpp::Time reference_tf_missing_since_{0, 0, RCL_ROS_TIME};
    std::vector<Eigen::Vector3d> active_waypoints_;
    int current_wp_{0};

    // ---------- 运行状态发布(running/goal_reached) ----------
    // 是否收到过目标：没收到过属于 idle，不上话题
    bool status_have_goal_{false};
    // 当前目标点是否已换算到 world 系（mode3 需要等第一帧参考 TF）
    // false 时不会发布有效 FinalGoal，控制器也不会产生到达确认。
    bool status_target_valid_{false};
    // 任务的**真实最终目标**（world 系），也是发布给控制器的最终目标。
    //   end_pt_ 会被 adjustGlobalTargetIfOccupied / 局部目标逻辑改写；
    //   FinalGoal 只发送 mission_goal_pt_（截断后为实际可达终点）。
    Eigen::Vector3d mission_goal_pt_{Eigen::Vector3d::Zero()};
    // 控制器确认后已发布 goal_reached（锁存，直到收到新目标）
    bool status_is_stop_{false};
    // 是否已有"上一次目标点"，用于重复路径去重
    bool status_goal_valid_{false};
    // 上一次用于判定的目标点（参考系/map）
    Eigen::Vector3d status_goal_ref_{Eigen::Vector3d::Zero()};
    // ---------- 最终目标上下文与控制器到达确认 ----------
    // 发给控制器的最终目标代数。只有“目标身份”变化/有效性变化时递增；
    //   TF 造成的世界位姿漂移不换代。控制器确认必须携带它。
    uint64_t goal_context_seq_{0};
    bool goal_context_valid_{false};
    bool goal_context_initialized_{false};
    // 发给控制器的最终目标世界位姿（可与 goal_context_seq_ 独立更新）。
    Eigen::Vector3d goal_context_goal_{Eigen::Vector3d::Zero()};
    // 用于判定目标身份的权威系目标点：mode3 参考系路径用 reference_end_pt_，
    //   其余情况（mode1/2、world 快照）用 world 系的 mission_goal_pt_。
    Eigen::Vector3d goal_context_identity_{Eigen::Vector3d::Zero()};
    // 控制器已发布到达确认（等 updatePlannerStatus 做目标/轨迹一致性校验）。
    bool controller_arrival_received_{false};
    uint64_t controller_arrival_goal_id_{0};
    int64_t controller_arrival_traj_id_{0};
    // 当前控制器到达尝试（final / close-to-goal）的唯一状态源。
    //   目标代次、目标位姿、轨迹 id 和期望状态都随它一起创建/失效。
    ArrivalWait arrival_wait_;
    // 上一次发布状态的时刻，用于心跳
    rclcpp::Time status_last_pub_time_{0, 0, RCL_ROS_TIME};
    // 持续失败/急停的起始时刻（用于 error 去抖）
    rclcpp::Time status_problem_since_{0, 0, RCL_ROS_TIME};
    // 上一次发布的状态（用于状态切换时立即上报）
    std::string status_last_state_;
    // 单发事件（goal_reached/failed/cancel）已成功发布、尚未成功补发 idle。
    //   正常情况下任务清理完成后立即补发 idle 并清零；补发失败时作为下一次
    //   非 idle/error 状态发布前的兜底，保证观察到的状态序列仍然是 event -> idle。
    bool status_idle_required_{false};
    // 当前状态从何时开始（用于 JSON 的 state_since_s；状态切换时更新）
    rclcpp::Time status_state_since_{0, 0, RCL_ROS_TIME};
    // 逻辑任务号：只有"新目标/新路径被真正接管"时 +1；pause→resume 同一任务不增加。
    uint64_t task_seq_{0};
    // 单发事件序号：每成功发布一次 failed / goal_reached / cancel +1，订阅端可据此去重/对齐。
    uint64_t event_seq_{0};
    // ---------- 可观测性：单发事件的粘性记录 ----------
    // failed / goal_reached 只发一帧（随后立即补发 idle），晚订阅者或短暂断链会漏掉，
    //   transient_local 也只保留最新那一帧。这里累计次数与最近一次的原因/时刻，
    //   随 1Hz 心跳一直带在 JSON 里，便于事后归因。
    int task_fail_events_{0};
    int task_reached_events_{0};
    std::string last_fail_reason_;
    rclcpp::Time last_fail_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_reached_time_{0, 0, RCL_ROS_TIME};
    // 本次 error 期间出现过的所有失败原因（去重、按首次出现顺序）
    std::vector<ReplanFailure> status_reasons_;
    // 【进程内终态】状态不可信、必须重启节点才能恢复。
    //   只在"确定性证据"成立时置位：连最小分配（停车轨迹）都失败。
    //   置位后恒报 error，不再自动清除；节点重启后内存重建 ⇒ 自然回 idle。
    bool status_fatal_{false};
    // 置位时刻（供 diagnostics 输出持续时长）
    rclcpp::Time status_fatal_since_{0, 0, RCL_ROS_TIME};
    // 【单发事件】本任务已判定"失败终结"，由 abandonMission() **立即发布**
    //   一帧 failed；清理完成后紧接着补发 idle（发布失败则下一拍补发）。
    bool status_task_failed_{false};
    // 【单发事件】本任务已按 /mission/control=cancel 清理并结束；
    //   立即发布一帧 cancel，成功后清除并紧接着补发 idle（发布失败则下一拍补发）。
    bool status_task_canceled_{false};
    // 门控状态名（可配置；下游若需兼容旧的 stopped，可把 disabled 配成 stopped）
    std::string status_name_disabled_{"disabled"};
    std::string status_name_paused_{"pause"};

    // 最近的失败原因（供 error 的 reason 字段）
    ReplanFailure status_reason_{ReplanFailure::NONE};
    // getLocalTarget 失败的具体原因（no_free_target / tf_unavailable）
    ReplanFailure last_target_failure_{ReplanFailure::NONE};

    // 外部任务控制：/mission/control 是否处于 pause（停止）
    bool externally_stopped_{false};
    // 最近一条可用的全局路径（/global_path）；resume 时用它重建
    nav_msgs::msg::Path::ConstSharedPtr last_global_path_;

    // ---------- pause 期间的锁存（resume 时用来"继续原任务"） ----------
    // 锁存"本次任务实际要去的点"（world 系）。
    //   取 mission_goal_pt_（adjust 后的实际终点），与最终目标上下文同一口径。

    //   resume 时若没有外部路径可用，就按它重新生成全局参考轨迹。
    Eigen::Vector3d resume_goal_pt_{Eigen::Vector3d::Zero()};
    bool have_resume_goal_{false};
    // 参考路径的 world 系快照（仅 mode3）。用于 resume 时参考 TF 已不可用的兜底：
    //   直接用它拟合全局轨迹，不再依赖 TF。参考系跳变时作废。

    std::vector<Eigen::Vector3d> resume_waypoints_;
    // global_data_ 里存的轨迹是否是 world 系（由 resume_waypoints_ 拟合而来）。
    //   true 时 getLocalTarget / monitorReferenceTransform 跳过参考系变换，
    //   避免对已经是 world 系的轨迹再做一次 toWorld（双重变换）。
    bool global_frame_is_world_{false};

    // resume 后"目标还没重建出来、正在重试"：任务仍属于 running（不是 failed），
    //   由 execFSMCallback 继续尝试重建；尝试次数用尽后 abandonMission("RESUME_FAILED")。
    bool resume_rebuild_pending_{false};
    // resume 重建已失败次数（预算为固定常量）。
    int resume_rebuild_fails_{0};
    // ---------- 门控期间收到的"待应用"目标 ----------
    // 冻结(motion_enabled=false)/暂停(pause)期间不能改 FSM 状态、不能规划，
    //   但收到的新目标/新路径要能生效：先记成 pending，解冻/恢复时统一应用。
    //   pending_goal_ 只能由 waypointCallback 在门控分支置位——
    //   不能用 have_target_ 判断"有没有新目标"：冻结时旧任务的 have_target_ 仍为真。
    bool pending_goal_{false};
    // 暂停/冻结期间收到的新 /global_path（mode3），等参考 TF 可用后再重放一次
    bool pending_path_{false};
    // pending_path_ 的 TF 探测节流时刻（每拍查 TF 太费，5Hz 足够）
    rclcpp::Time last_pending_path_check_{0, 0, RCL_ROS_TIME};

    bool flag_escape_emergency_;

    /* ROS utils */
    rclcpp::Node *node_{nullptr};
    // TF 缓冲与监听器：用来查询“参考坐标系 → world”的变换（navi_mode=3 用）
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    // 两个定时器：exec_timer_ 每 10ms 驱动状态机；safety_timer_ 每 50ms 查碰撞
    rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_, self_inflation_timer_;
    // 启动自检：确认冻结信号（/planning/execution_frozen）有发布端
    rclcpp::TimerBase::SharedPtr startup_link_timer_;
    int link_check_attempts_{0};
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr execution_frozen_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motion_enabled_sub_;
    // 控制器→FSM：最终到达确认（goal_id / traj_id）
    rclcpp::Subscription<scan_planner_msgs::msg::GoalArrival>::SharedPtr goal_arrival_sub_;
    // FSM→控制器：最终目标上下文（仅在任务目标变化/有效性变化时发布）
    rclcpp::Publisher<scan_planner_msgs::msg::FinalGoal>::SharedPtr final_goal_pub_;
    // 任务控制：/mission/control（pause 停 / resume 继续）
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_control_sub_;
    rclcpp::Publisher<scan_planner_msgs::msg::Bspline>::SharedPtr bspline_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_path_pub_;
    rclcpp::Publisher<scan_planner_msgs::msg::DataDisp>::SharedPtr data_disp_pub_;
    // 运行时限速：控制器订阅，保证执行层与规划层用同一个上限
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr speed_limit_pub_;
    // 外部速度上限输入：标准 Float64、默认 QoS；由 applyRuntimeSpeedLimit() 统一应用。
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_limit_input_sub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr self_inflation_pub_;
    // 倾斜双圆柱 + 姿态轴线 + 角度文字（独立话题/命名空间）
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr body_pose_visual_pub_;
    // 运行状态话题：idle/running/单发事件/pause/error 均通过该发布器上报
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    // 诊断话题：计数器/失败分布/规划耗时，供 rqt/仪表盘直接消费
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_pub_;

    // ---------- 辅助函数（内部使用） ----------
    /* helper functions */
    bool callReboundReplan(ReplanInitMode init_mode); // front-end and back-end method
    bool callReboundReplanImpl(ReplanInitMode init_mode);
    // 顺序尝试显式候选：reuse（若允许）→ guide → random；任一成功即停止。
    bool tryReplanCandidates(bool allow_reuse);
    // 同一目标下，当前是否存在可复用的上一条局部轨迹。
    bool reuseCandidateAvailable();
    void handleReplanMemoryError(double plan_ms);
    // front-end and back-end method
    // clear_trajectory=true：停车轨迹只作为清除指令，控制器收到后清空当前轨迹并进入 no_traj。
    bool callEmergencyStop(Eigen::Vector3d stop_pos, bool clear_trajectory = false);
    // 急停处理的前半段：仅在 flag_escape_emergency_ 置位时发送一次静止停车轨迹。
    bool emitEmergencyStopIfPending(bool clear_trajectory = false);
    bool planFromCurrentTraj();
    void setStartStateFromOdomOrCurrentTraj();
    // mode3 所有局部规划的统一起点状态：x/y 与速度取当前 odom；
    // z 随后在 getLocalTarget() 中取参考高度，z 向边界导数清零。
    void setStartStateFromOdomActual();
    // 起点 footprint 严格检查（当前 odom、当前 yaw、当前膨胀地图）。
    bool startFootprintValid() const;
    // 放弃当前任务（give-up / 急停退出）：清目标并复位状态话题
    void abandonMission(const char *reason);
    // 全局轨迹是否可用（navi_mode=3 下 resume 前必须为真）
    bool hasUsableGlobalTraj() const;
    // 把实测位置投影到当前局部轨迹，返回对应轨迹时刻（时间冻结与兜底判定共用）
    double projectOdomToTrajParam(double t_hint) const;
    // FSM 侧后继缺失兜底：检查剩余弧长是否已不足安全停车距离。
    bool maybeTriggerFallbackStop();
    void rebuildFallbackArcData();
    double fallbackRemainingLength(double t) const;
    double fallbackRemainingMaxSpeed(double t) const;
    bool fallbackFinalApproachActive() const;

    // 切换状态（例如从 GEN_NEW_TRAJ 切到 EXEC_TRAJ），并打印日志。
    //   cause 是结构化原因，detail 仅用于保留诊断上下文。
    //   只有真正的状态切换会重置各状态入口语义；同状态调用不再累计重试次数。
    void changeFSMExecState(FSM_EXEC_STATE new_state, FsmTransitionCause cause,
                            const string &detail = "");
    // 开始一轮新的局部轨迹生成上下文：归还 guide 的首次尝试机会。
    void resetGuideAttemptForNewPlanningContext(const char *reason);
    // GEN_NEW_TRAJ 的初值策略：本上下文第一次调用返回 kGuide，之后返回 kRandom。
    ReplanInitMode nextGenerationInitMode();
    void printFSMExecState();

    void planGlobalTrajbyGivenWps();
    bool planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints,
                                   GlobalPathTiming *timing = nullptr);
    bool planNextWaypoint();
    bool isWaypointSequenceMode() const;
    bool adjustGlobalTargetIfOccupied();
    //   mode1/mode2 与 mode3 共用（后者需再把结果写回 reference_end_pt_）。
    // 重置"任务级目标状态"（截断/降级标记与可达点缓存）。
    //   三个目标入口在确认"这是新目标"后、且必须在
    //   adjustGlobalTargetIfOccupied 之前调用。
    void resetMissionGoalState();
    // 清掉控制器到达确认与等待状态。目标失效、参考系跳变、任务边界时调用，
    //   避免用旧目标/旧轨迹的确认产生 goal_reached。
    void resetControllerArrival();
    // 只清确认，不动到达等待上下文（用于目标点变化但仍在同一最终阶段的情况）。
    void resetControllerArrivalAck();
    // 到达等待的统一生命周期接口：创建时绑定当前目标/轨迹/期望状态，
    //   结束/上下文失效时一次性清理等待、目标快照和控制器确认。
    void beginFinalArrivalWait(const char* reason);
    void beginCloseToGoalWait(const char* reason);
    void endArrivalWait(const char* reason);
    bool hasFinalArrivalWait() const;
    bool hasCloseToGoalWait() const;
    bool arrivalWaitContextValid() const;
    bool ensureArrivalWaitContextValid(const char* where);
    // 当前是否处于"真正的任务最终目标"范围：mode1/3 始终是；mode2 仅最后一个航点。
    bool isFinalTaskGoalActive() const;
    // 根据 mission_goal_pt_ / target_valid / 模式决定是否发布 FinalGoal 上下文。
    //   只有目标身份真正变化/有效性变化时才递增 goal_id；
    //   TF 导致的世界位姿漂移只更新 FinalGoal.goal，不换代、不动到达确认。
    void refreshFinalGoalContext();
    // 返回决定 goal_id 的权威目标点（见 goal_context_identity_ 注释）。
    Eigen::Vector3d finalGoalIdentityPoint() const;
    // 当前任务目标不再可信：置 target_valid=false 并清控制器确认/等待状态。
    //   新目标/重建任务开始时先调用，只有真正换算成功后才重新置 true。
    void invalidateTaskTarget();
    // 开始一个“逻辑任务”：task_id 递增。只在新目标/新路径被真正接管时调用；
    //   resume 继续原任务不调用。
    void beginLogicalTask();
    // 任务边界：清 pause/门控期间的待应用目标/路径与 world 快照
    void clearResumeLatch();
    // 任务边界：清任务级目标状态（截断/降级标记 + 可达点缓存）
    void clearMissionGoalState();
    // 重建本任务的全局参考轨迹：① 缓存 Path（需其坐标系可换算）→ ② world 快照
    //   → ③ 锁存目标。返回 true 表示 have_target_ 已就绪。
    //   resume 首次调用与"重建失败后的重试"共用，保证两条路径判定一致。
    bool rebuildTaskTarget();
    // 若 resume 时已在锁存目标附近：进入等待控制器确认（或推进 mode2 中间航点），返回 true。
    bool resumeAsArrivalIfAtGoal();
    // 从全局轨迹上取“前方 planning_horizon 米处”的点，作为局部目标
    bool getLocalTarget();
    // 原子地更新本轮局部目标：point / t / is_traj_end / last_progress_time_。
    //   防止“改了 target_t 但忘了同步 last_progress_time_”再次出现（根因 B）。
    void setLocalTarget(const Eigen::Vector3d &point, double t, bool is_traj_end,
                        double &target_t);

    // 外部输入话题 /local_planner/set_speed_limit 的回调：校验后更新运行时限速。
    void speedLimitInputCallback(const std_msgs::msg::Float64::ConstSharedPtr msg);
    // 按请求值写入运行时限速；有效值变化时置重规划标记。
    void applyRuntimeSpeedLimit(double requested, const char *source);
    // 发布当前限速到 planning/speed_limit（控制器订阅）。
    void publishSpeedLimit();
    // 查询“参考坐标系 → world”的变换；查不到（超时等）时返回 false
    bool lookupReferenceTransform(Eigen::Isometry3d &reference_to_world);
    // 按显式 frame_id 查 "frame -> world" 变换。
    //   lookupReferenceTransform() 等价于 lookupTransformToWorld(reference_frame_id_, ...)；
    //   pending 路径必须用它自己 header 里的坐标系探测，不能复用 reference_frame_id_
    //   （后者记的是"当前正在执行的那条路径"的坐标系）。
    bool lookupTransformToWorld(const std::string &frame_id, Eigen::Isometry3d &frame_to_world);
    // 取“本次规划实际要用的”参考系变换：global_data_ 已是 world 系时返回单位阵。
    //   ok=false 表示参考 TF 不可用（仅 mode3 且非 world 快照时会失败）。
    Eigen::Isometry3d effectiveReferenceTransform(bool &ok);
    // 复位参考 TF 的停机/跳变状态（任务边界：pause、任务终结）。
    //   否则 reference_tf_stop_ 一旦置位就再也没有机会清除（清它的地方只有
    //   EMERGENCY_STOP 的 TF_RECOVERED 分支），resume 后 TF 再丢也不会急停。
    void resetReferenceTfStopState();
    // 监控参考 TF 的新鲜度与跳变；返回 true 表示当前应停止推进
    bool monitorReferenceTransform();
    void finishProcess();
    // 发布机器人自身外形（前后两个圆柱），在 RViz 里看得到
    void publishSelfInflationMarker();
    // 发布倾斜双圆柱 / 姿态轴线 / 角度文字（仅观测，不参与控制）
    void publishBodyPoseVisualization();
    void publishLocalPath(const UniformBspline &trajectory);
    double getOdomYaw() const;
    // 重规划起点若落在膨胀层里，沿"起点→局部目标"方向前推到最近的自由格
    bool pushStartPtOutOfInflation();
    double estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    void updateLocalTrajTimeFreeze();
    // 收到新目标时调用：进入 running 并清掉 goal_reached/确认状态
    void armPlannerStatus();
    // 每个 tick 刷新最终目标上下文、校验控制器到达确认并用心跳周期重发状态
    void updatePlannerStatus();
    void motionEnabledCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg);
    // 当前段已到达局部目标：推进航点或结束本段
    void completeCurrentSegment(const char *reason);
    // 把 local_data_ 里的当前轨迹打包发布；final_segment 表示该轨迹是否最终段。
    void publishCurrentTrajectory(bool final_segment = false);
    // 向 /local_planner/status 发布状态（空串不发布）。
    //   单发事件后若 idle 尚未补发，则任意非 idle/error 状态发布前先补一帧 idle；
    //   正常情况下清理路径会立即补发，这里只作为补发失败时的兜底。
    void publishPlannerStatus(const std::string &state);
    // 实际发布一帧状态；不处理单发事件后的 idle 兜底（由 publishPlannerStatus 调度）。
    void publishPlannerStatusFrame(const std::string &state);
    // 单发事件清理完成后立即补发 idle；发布失败保留 status_idle_required_ 供后续兜底。
    void publishIdleAfterSingleShot();
    // 同上，但把内存分配失败挡在 FSM 之外（fatal 期间堆可能仍不可用）。
    //   返回 false = 这一帧没发出去，调用方据此保留单发标记以便下一拍补发。
    bool publishPlannerStatusSafe(const std::string &state);
    // 把门控（未使能/暂停/error 锁存）施加到状态名上。
    //   发布与"是否算状态切换"两处必须用同一个函数，否则会出现
    //   "比较用原始值、存储用门控值"导致每拍都判定为切换并重复发布。
    std::string gateStatusName(const std::string &state) const;
    // status 话题专用门控：不再用 disabled 覆盖任务状态，仅保留 error 锁存
    std::string gateStatusNameForStatus(const std::string &state) const;
    // 把状态拼成 JSON（state / msgs / state_since / task_id / event_seq）
    std::string buildStatusJson(const std::string &state, uint64_t event_seq,
                                const rclcpp::Time &state_since);
    // 运行统计与诊断
    void recordReplanResult(bool ok, ReplanFailure reason, double ms);
    void updateHealthSummary();
    std::string buildDiagnosticsJson();
    std::string buildFailureCountsJson() const;
    void logRunSummary(const char *event);
    // “如果没有门控，本该报什么状态”（只读、无副作用），供 JSON 的 inner 字段使用
    std::string statusInnerState() const;
    // 距 stamp 过去的秒数；未置位（0）时返回 0
    double ageSince(const rclcpp::Time &stamp) const;
    // 记录一次失败原因（设为当前原因，并累积到本次 error 的原因列表）
    void setStatusReason(ReplanFailure r);
    // 任务控制回调：pause / resume / cancel
    void missionControlCallback(const std_msgs::msg::String::ConstSharedPtr &msg);
    // 外部 pause：切到急停状态并用急停前半段下发静止轨迹，保留当前任务上下文
    void applyPauseCommand();
    // 外部 resume：解除暂停门控，切到 GEN_NEW_TRAJ 从当前 odom 重规划
    void applyResumeCommand();
    // 外部 cancel：急停轨迹 → 清除任务/全局/局部状态 → WAIT_TARGET
    void applyCancelCommand();
    // 用 world 系航点直接拟合全局轨迹（resume 第 2 级，不依赖参考 TF）
    bool planGlobalFromWorldWaypoints(const std::vector<Eigen::Vector3d> &waypoints);
    // 用 world 系目标重建全局轨迹（resume 第 3 级，mode1/2 主路径）
    bool planGlobalFromWorldGoal(const Eigen::Vector3d &goal_pt);
    // 进入进程内终态 error（只在确定性证据成立时调用）
    void enterFatalError(const char *reason);

    // ---------- ROS 回调函数（收到消息/定时器到点时被自动调用） ----------
    /* ROS functions */
    // 【核心】10ms 定时器回调：状态机的主循环
    void execFSMCallback();
    // 50ms 定时器回调：检查轨迹前段是否会撞到障碍
    void checkCollisionCallback();
    void rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg);
    void waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
    // 门控（未使能/暂停）期间收到新目标：只锁存 + 置 pending，不改 FSM 状态
    void cacheGoalWhileGated(const Eigen::Vector3d &goal_pt, const char *why);
    // is_resume=true 表示"同一个任务继续"（pause 后的重建）。
    //   它**不**决定是否重置任务级目标状态：那由"目标是否真的变了"决定——
    //   同一条路径被周期性重发时必须保持幂等，暂停期间换了目标则必须重置。
    void pathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg, bool is_resume = false);
    void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
    void executionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg);
    // 控制器发布最终到达确认
    void goalArrivalCallback(const scan_planner_msgs::msg::GoalArrival::ConstSharedPtr &msg);
    // 启动自检：冻结信号（/planning/execution_frozen）的发布者数量
    void checkExecutionFrozenLink();

    bool checkCollision();

  public:
    SCANReplanFSM(/* args */)
    {
    }
    ~SCANReplanFSM();

    // 唯一对外入口：做全部初始化（读参数、订阅话题、建定时器）
    void init(rclcpp::Node *node);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace scan_planner

#endif
