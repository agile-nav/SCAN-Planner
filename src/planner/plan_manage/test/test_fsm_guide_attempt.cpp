// ============================================================================
// 文件：test/test_fsm_guide_attempt.cpp
//
// 【测什么】GEN_NEW_TRAJ 的初始候选策略：
//   * 一个局部规划上下文中只会使用一次 guide，之后同一上下文内使用 random；
//   * 只有真实的上下文切换/显式复位才能重新获得 guide 机会；
//   * 已经处于 GEN_NEW_TRAJ 时的同状态通知不会消耗或重置 guide 机会。
//
// 【为什么重要】
//   原来的实现用“同一状态被连续调用了几次”推断 guide/random，resume / 新路径
//   等同状态通知会污染计数，使第一次规划错误地跳过 guide。这个测试把策略和
//   状态切换边界锁住，避免以后再次把同状态通知当作重试。
//
// 同时覆盖统一到达等待（final / close-to-goal）的生命周期：目标快照冻结、
//   期望状态不匹配即清理、轨迹变化使等待失效、确认缓存与等待一起清理。
// 另外覆盖 odom twist 从 child_frame_id 机体系到 world 世界系的转换。
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <plan_manage/scan_replan_fsm.h>

namespace scan_planner
{
// 仅单测：允许设置 node_ / 枚举状态并直接驱动 guide 初值策略。
class SCANReplanFSMTestAccess
{
public:
  static void setNode(SCANReplanFSM &fsm, rclcpp::Node *node)
  {
    fsm.node_ = node;
  }
  static void setReferencePathMode(SCANReplanFSM &fsm)
  {
    fsm.navi_mode_ = SCANReplanFSM::REFERENCE_PATH;
  }
  static void handleOdometry(SCANReplanFSM &fsm, const nav_msgs::msg::Odometry &odom)
  {
    fsm.odometryCallback(std::make_shared<nav_msgs::msg::Odometry>(odom));
  }
  static Eigen::Vector3d odomVelocity(const SCANReplanFSM &fsm)
  {
    return fsm.odom_vel_;
  }
  static void setOdomKinematics(SCANReplanFSM &fsm, const Eigen::Vector3d &position,
                                const Eigen::Vector3d &velocity,
                                const Eigen::Vector3d &acceleration)
  {
    fsm.odom_pos_ = position;
    fsm.odom_vel_ = velocity;
    fsm.odom_acc_ = acceleration;
  }
  static void setMode3StartStateFromOdom(SCANReplanFSM &fsm)
  {
    fsm.setStartStateFromOdomActual();
  }
  static Eigen::Vector3d startPosition(const SCANReplanFSM &fsm)
  {
    return fsm.start_pt_;
  }
  static Eigen::Vector3d startVelocity(const SCANReplanFSM &fsm)
  {
    return fsm.start_vel_;
  }
  static Eigen::Vector3d startAcceleration(const SCANReplanFSM &fsm)
  {
    return fsm.start_acc_;
  }
  static void setReplanState(SCANReplanFSM &fsm)
  {
    fsm.exec_state_ = SCANReplanFSM::REPLAN_TRAJ;
  }
  static void setGenState(SCANReplanFSM &fsm)
  {
    fsm.exec_state_ = SCANReplanFSM::GEN_NEW_TRAJ;
  }
  static void setGuideAttempted(SCANReplanFSM &fsm, bool attempted)
  {
    fsm.guide_attempted_for_current_reference_ = attempted;
  }
  static bool guideAttempted(const SCANReplanFSM &fsm)
  {
    return fsm.guide_attempted_for_current_reference_;
  }
  static ReplanInitMode nextGenerationInitMode(SCANReplanFSM &fsm)
  {
    return fsm.nextGenerationInitMode();
  }
  static void resetGuideAttempt(SCANReplanFSM &fsm, const char *reason)
  {
    fsm.resetGuideAttemptForNewPlanningContext(reason);
  }
  static void changeStateToGen(SCANReplanFSM &fsm, std::string trigger)
  {
    fsm.changeFSMExecState(SCANReplanFSM::GEN_NEW_TRAJ,
                           FsmTransitionCause::InternalProgress, trigger);
  }

  // 最终目标上下文测试辅助：构造 mode3 参考系目标、设置权威目标点与快照。
  static void prepareFinalGoalContext(SCANReplanFSM &fsm, rclcpp::Node *node)
  {
    fsm.navi_mode_ = SCANReplanFSM::REFERENCE_PATH;
    fsm.global_frame_is_world_ = false;
    fsm.status_fatal_ = false;
    fsm.status_is_stop_ = false;
    fsm.status_have_goal_ = true;
    fsm.status_target_valid_ = true;
    fsm.final_goal_pub_ =
        node->create_publisher<scan_planner_msgs::msg::FinalGoal>(
            "planning/final_goal", rclcpp::QoS(1).reliable().transient_local());
  }
  static void setReferenceEnd(SCANReplanFSM &fsm, double x)
  {
    fsm.reference_end_pt_ = Eigen::Vector3d(x, 0.0, 0.0);
  }
  static void setMissionGoal(SCANReplanFSM &fsm, double x)
  {
    fsm.mission_goal_pt_ = Eigen::Vector3d(x, 0.0, 0.0);
  }
  static void setControllerArrivalReceived(SCANReplanFSM &fsm, bool received)
  {
    fsm.controller_arrival_received_ = received;
  }
  static bool controllerArrivalReceived(const SCANReplanFSM &fsm)
  {
    return fsm.controller_arrival_received_;
  }
  static void setExecStateExec(SCANReplanFSM &fsm)
  {
    fsm.exec_state_ = SCANReplanFSM::EXEC_TRAJ;
  }
  static void attachPlannerManager(SCANReplanFSM &fsm)
  {
    fsm.planner_manager_ = std::make_unique<scan_planner::SCANPlannerManager>();
    fsm.planner_manager_->local_data_.traj_id_ = 0;
  }
  static void setLocalTrajId(SCANReplanFSM &fsm, int id)
  {
    fsm.planner_manager_->local_data_.traj_id_ = id;
  }
  static void setFinalArrivalWait(SCANReplanFSM &fsm)
  {
    fsm.arrival_wait_ = SCANReplanFSM::ArrivalWait{};
    fsm.arrival_wait_.kind = SCANReplanFSM::ArrivalWaitKind::FINAL_ACK;
    fsm.arrival_wait_.goal_id = fsm.goal_context_seq_;
    fsm.arrival_wait_.goal = fsm.goal_context_goal_;
    fsm.arrival_wait_.traj_id = fsm.planner_manager_
        ? static_cast<int64_t>(fsm.planner_manager_->local_data_.traj_id_) : -1;
    fsm.arrival_wait_.expected_state = SCANReplanFSM::EXEC_TRAJ;
  }
  static void setCloseToGoalWait(SCANReplanFSM &fsm)
  {
    fsm.arrival_wait_ = SCANReplanFSM::ArrivalWait{};
    fsm.arrival_wait_.kind = SCANReplanFSM::ArrivalWaitKind::CLOSE_CONFIRM;
    fsm.arrival_wait_.goal_id = fsm.goal_context_seq_;
    fsm.arrival_wait_.goal = fsm.goal_context_goal_;
    fsm.arrival_wait_.traj_id = fsm.planner_manager_
        ? static_cast<int64_t>(fsm.planner_manager_->local_data_.traj_id_) : -1;
    fsm.arrival_wait_.expected_state = fsm.exec_state_;
  }
  static void beginFinalArrivalWait(SCANReplanFSM &fsm)
  {
    fsm.beginFinalArrivalWait("test_final");
  }
  static bool finalArrivalWaiting(const SCANReplanFSM &fsm)
  {
    return fsm.hasFinalArrivalWait();
  }
  static bool closeToGoalWaiting(const SCANReplanFSM &fsm)
  {
    return fsm.hasCloseToGoalWait();
  }
  static bool arrivalWaitContextValid(const SCANReplanFSM &fsm)
  {
    return fsm.arrivalWaitContextValid();
  }
  static bool ensureArrivalWaitContextValid(SCANReplanFSM &fsm, const char *where)
  {
    return fsm.ensureArrivalWaitContextValid(where);
  }
  static void endArrivalWait(SCANReplanFSM &fsm, const char *reason)
  {
    fsm.endArrivalWait(reason);
  }
  static void changeStateToExec(SCANReplanFSM &fsm)
  {
    fsm.changeFSMExecState(SCANReplanFSM::EXEC_TRAJ,
                           FsmTransitionCause::InternalProgress, "test_exec");
  }
  static void changeStateToReplan(SCANReplanFSM &fsm)
  {
    fsm.changeFSMExecState(SCANReplanFSM::REPLAN_TRAJ,
                           FsmTransitionCause::InternalProgress, "test_replan");
  }
  static void refreshFinalGoalContext(SCANReplanFSM &fsm)
  {
    fsm.refreshFinalGoalContext();
  }
  static uint64_t goalContextSeq(const SCANReplanFSM &fsm)
  {
    return fsm.goal_context_seq_;
  }
  static double goalContextX(const SCANReplanFSM &fsm)
  {
    return fsm.goal_context_goal_.x();
  }
  static double goalContextIdentityX(const SCANReplanFSM &fsm)
  {
    return fsm.goal_context_identity_.x();
  }
  static bool goalContextValid(const SCANReplanFSM &fsm)
  {
    return fsm.goal_context_valid_;
  }
};
}  // namespace scan_planner

namespace
{
// FSM 析构时会调用 logRunSummary；测试不启动完整 init，因此退出作用域前必须清掉 node_。
struct FsmNodeGuard
{
  scan_planner::SCANReplanFSM &fsm;
  ~FsmNodeGuard()
  {
    scan_planner::SCANReplanFSMTestAccess::setNode(fsm, nullptr);
  }
};

std::shared_ptr<rclcpp::Node> makeNode()
{
  return std::make_shared<rclcpp::Node>("fsm_guide_attempt_test");
}
}  // namespace

TEST(FsmOdomFrame, RotatesChildFrameTwistIntoWorld)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::setReferencePathMode(fsm);

  nav_msgs::msg::Odometry odom;
  odom.pose.pose.orientation.w = 1.0;
  odom.twist.twist.linear.x = 0.6;
  odom.twist.twist.linear.y = 0.2;
  odom.twist.twist.linear.z = -0.05;

  // 单位姿态时，world 系速度与 child 系 twist 相同。
  scan_planner::SCANReplanFSMTestAccess::handleOdometry(fsm, odom);
  Eigen::Vector3d velocity = scan_planner::SCANReplanFSMTestAccess::odomVelocity(fsm);
  EXPECT_NEAR(velocity.x(), 0.6, 1e-12);
  EXPECT_NEAR(velocity.y(), 0.2, 1e-12);
  EXPECT_NEAR(velocity.z(), -0.05, 1e-12);

  // yaw=90° 时必须在同一个回调里先使用本帧姿态旋转，而不是沿用上一帧姿态。
  const double yaw = 3.14159265358979323846 / 2.0;
  odom.pose.pose.orientation.z = std::sin(yaw / 2.0);
  odom.pose.pose.orientation.w = std::cos(yaw / 2.0);
  scan_planner::SCANReplanFSMTestAccess::handleOdometry(fsm, odom);
  velocity = scan_planner::SCANReplanFSMTestAccess::odomVelocity(fsm);
  EXPECT_NEAR(velocity.x(), -0.2, 1e-12);
  EXPECT_NEAR(velocity.y(), 0.6, 1e-12);
  EXPECT_NEAR(velocity.z(), -0.05, 1e-12);
}

TEST(FsmMode3StartState, ZerosVerticalBoundaryDerivatives)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::setReferencePathMode(fsm);

  const Eigen::Vector3d position(1.0, 2.0, 3.0);
  const Eigen::Vector3d velocity(0.6, 0.2, -0.4);
  const Eigen::Vector3d acceleration(-0.5, 0.1, 0.9);
  scan_planner::SCANReplanFSMTestAccess::setOdomKinematics(
      fsm, position, velocity, acceleration);

  scan_planner::SCANReplanFSMTestAccess::setMode3StartStateFromOdom(fsm);

  // 位置与水平边界导数保持真实 odom；只有 z 向速度和加速度被当作非控制量清零。
  const Eigen::Vector3d start_position =
      scan_planner::SCANReplanFSMTestAccess::startPosition(fsm);
  const Eigen::Vector3d start_velocity =
      scan_planner::SCANReplanFSMTestAccess::startVelocity(fsm);
  const Eigen::Vector3d start_acceleration =
      scan_planner::SCANReplanFSMTestAccess::startAcceleration(fsm);
  EXPECT_NEAR(start_position.x(), position.x(), 1e-12);
  EXPECT_NEAR(start_position.y(), position.y(), 1e-12);
  EXPECT_NEAR(start_position.z(), position.z(), 1e-12);
  EXPECT_NEAR(start_velocity.x(), velocity.x(), 1e-12);
  EXPECT_NEAR(start_velocity.y(), velocity.y(), 1e-12);
  EXPECT_NEAR(start_velocity.z(), 0.0, 1e-12);
  EXPECT_NEAR(start_acceleration.x(), acceleration.x(), 1e-12);
  EXPECT_NEAR(start_acceleration.y(), acceleration.y(), 1e-12);
  EXPECT_NEAR(start_acceleration.z(), 0.0, 1e-12);
}

TEST(FsmGuideAttempt, ConsumesGuideOnceThenRandom)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());

  scan_planner::SCANReplanFSMTestAccess::setGuideAttempted(fsm, false);
  EXPECT_EQ(scan_planner::SCANReplanFSMTestAccess::nextGenerationInitMode(fsm),
            scan_planner::ReplanInitMode::kGuide);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::guideAttempted(fsm));

  // guide 失败后，同一个上下文内的重试必须走 random。
  EXPECT_EQ(scan_planner::SCANReplanFSMTestAccess::nextGenerationInitMode(fsm),
            scan_planner::ReplanInitMode::kRandom);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::guideAttempted(fsm));
}

TEST(FsmGuideAttempt, OnlyRealTransitionIntoGenResetsAttempt)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());

  // 从 REPLAN_TRAJ 真正进入 GEN_NEW_TRAJ：这是一轮新的规划上下文。
  scan_planner::SCANReplanFSMTestAccess::setReplanState(fsm);
  scan_planner::SCANReplanFSMTestAccess::setGuideAttempted(fsm, true);
  scan_planner::SCANReplanFSMTestAccess::changeStateToGen(fsm, "test_real_entry");
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::guideAttempted(fsm));
}

TEST(FsmGuideAttempt, SameStateNotificationDoesNotResetAttempt)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());

  // 已经在 GEN_NEW_TRAJ 时收到 resume/新路径等通知，不能重新开始 guide。
  scan_planner::SCANReplanFSMTestAccess::setGenState(fsm);
  scan_planner::SCANReplanFSMTestAccess::setGuideAttempted(fsm, true);
  scan_planner::SCANReplanFSMTestAccess::changeStateToGen(fsm, "test_same_state");
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::guideAttempted(fsm));
}

TEST(FsmGuideAttempt, ResumeNotificationAfterPathDoesNotConsumeGuide)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());

  // 还原“不贴合全局路径”的核心事件序列：
  //   REPLAN --(new path)--> GEN --(resume 同状态通知)--> GEN
  // 旧实现把第二个同状态调用累加进重试计数，导致第一次规划跳过 guide。
  scan_planner::SCANReplanFSMTestAccess::setReplanState(fsm);
  scan_planner::SCANReplanFSMTestAccess::setGuideAttempted(fsm, true);
  scan_planner::SCANReplanFSMTestAccess::changeStateToGen(fsm, "test_new_path");
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::guideAttempted(fsm));

  scan_planner::SCANReplanFSMTestAccess::changeStateToGen(fsm, "test_resume_same_state");
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::guideAttempted(fsm));
  EXPECT_EQ(scan_planner::SCANReplanFSMTestAccess::nextGenerationInitMode(fsm),
            scan_planner::ReplanInitMode::kGuide);
}

TEST(FsmGuideAttempt, ExplicitContextResetReArmsGuide)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());

  scan_planner::SCANReplanFSMTestAccess::setGuideAttempted(fsm, true);
  scan_planner::SCANReplanFSMTestAccess::resetGuideAttempt(fsm, "test_context_reset");
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::guideAttempted(fsm));
  EXPECT_EQ(scan_planner::SCANReplanFSMTestAccess::nextGenerationInitMode(fsm),
            scan_planner::ReplanInitMode::kGuide);
}

TEST(FsmFinalGoalContext, TfDriftKeepsGoalIdAndFreezesFinalArrival)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::prepareFinalGoalContext(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::setReferenceEnd(fsm, 1.0);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 1.0);

  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::goalContextValid(fsm));
  EXPECT_EQ(scan_planner::SCANReplanFSMTestAccess::goalContextSeq(fsm), 1u);
  EXPECT_DOUBLE_EQ(scan_planner::SCANReplanFSMTestAccess::goalContextIdentityX(fsm), 1.0);

  // 参考系目标未变，只有 TF 换算后的 world 位姿漂移 >5cm：
  //   goal_id 不变，也不得清掉已有到达确认。
  scan_planner::SCANReplanFSMTestAccess::setControllerArrivalReceived(fsm, true);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 1.08);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);
  EXPECT_EQ(scan_planner::SCANReplanFSMTestAccess::goalContextSeq(fsm), 1u);
  EXPECT_NEAR(scan_planner::SCANReplanFSMTestAccess::goalContextX(fsm), 1.08, 1e-9);
  EXPECT_DOUBLE_EQ(scan_planner::SCANReplanFSMTestAccess::goalContextIdentityX(fsm), 1.0);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::controllerArrivalReceived(fsm));

  // 进入最终到达等待后，即使 TF 再改变 world 目标，本次尝试锁定的
  //   goal_id 和目标点世界坐标也不再变化。
  scan_planner::SCANReplanFSMTestAccess::setFinalArrivalWait(fsm);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 1.20);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::finalArrivalWaiting(fsm));
  EXPECT_EQ(scan_planner::SCANReplanFSMTestAccess::goalContextSeq(fsm), 1u);
  EXPECT_NEAR(scan_planner::SCANReplanFSMTestAccess::goalContextX(fsm), 1.08, 1e-9);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::controllerArrivalReceived(fsm));
}

TEST(FsmFinalGoalContext, RealTargetChangeAdvancesIdAndCancelsAttempt)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::prepareFinalGoalContext(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::setReferenceEnd(fsm, 1.0);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 1.0);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);

  scan_planner::SCANReplanFSMTestAccess::setControllerArrivalReceived(fsm, true);
  scan_planner::SCANReplanFSMTestAccess::setFinalArrivalWait(fsm);
  // 真正的新参考目标：目标身份变化，必须换代并结束旧到达尝试。
  scan_planner::SCANReplanFSMTestAccess::setReferenceEnd(fsm, 2.0);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 2.0);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);

  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::finalArrivalWaiting(fsm));
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::controllerArrivalReceived(fsm));
  EXPECT_EQ(scan_planner::SCANReplanFSMTestAccess::goalContextSeq(fsm), 2u);
  EXPECT_DOUBLE_EQ(scan_planner::SCANReplanFSMTestAccess::goalContextIdentityX(fsm), 2.0);
  EXPECT_NEAR(scan_planner::SCANReplanFSMTestAccess::goalContextX(fsm), 2.0, 1e-9);
}

TEST(FsmArrivalWait, FinalWaitSurvivesExecEntryButEndsOnReplan)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::prepareFinalGoalContext(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::setReferenceEnd(fsm, 1.0);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 1.0);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);

  // 模拟 callReboundReplan(): 在 GEN/REPLAN 中发布最终轨迹并创建等待，随后才切到 EXEC。
  scan_planner::SCANReplanFSMTestAccess::setReplanState(fsm);
  scan_planner::SCANReplanFSMTestAccess::beginFinalArrivalWait(fsm);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::finalArrivalWaiting(fsm));
  scan_planner::SCANReplanFSMTestAccess::changeStateToExec(fsm);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::finalArrivalWaiting(fsm));

  // 真正离开 EXEC（例如安全/常规重规划）后，旧最终到达尝试必须结束。
  scan_planner::SCANReplanFSMTestAccess::changeStateToReplan(fsm);
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::finalArrivalWaiting(fsm));
}

TEST(FsmArrivalWait, CloseWaitEndsWhenStateLeavesOwnerState)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::setGenState(fsm);
  scan_planner::SCANReplanFSMTestAccess::setCloseToGoalWait(fsm);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::closeToGoalWaiting(fsm));
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::finalArrivalWaiting(fsm));

  scan_planner::SCANReplanFSMTestAccess::changeStateToReplan(fsm);
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::closeToGoalWaiting(fsm));
}

TEST(FsmArrivalWait, ContextGuardEndsWaitOnTrajectoryOrStateChange)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::prepareFinalGoalContext(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::setReferenceEnd(fsm, 1.0);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 1.0);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);
  scan_planner::SCANReplanFSMTestAccess::attachPlannerManager(fsm);
  scan_planner::SCANReplanFSMTestAccess::setExecStateExec(fsm);
  scan_planner::SCANReplanFSMTestAccess::beginFinalArrivalWait(fsm);

  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::arrivalWaitContextValid(fsm));
  scan_planner::SCANReplanFSMTestAccess::setControllerArrivalReceived(fsm, true);
  scan_planner::SCANReplanFSMTestAccess::setLocalTrajId(fsm, 1);
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::arrivalWaitContextValid(fsm));
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::ensureArrivalWaitContextValid(
      fsm, "test_traj_changed"));
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::finalArrivalWaiting(fsm));
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::controllerArrivalReceived(fsm));

  // 再次建立有效等待，然后模拟一个被漏掉的状态切换（直接改 exec_state_）：
  //   有效性守卫仍须在消费前把它结束，而不是接受旧 ack 或触发旧超时。
  scan_planner::SCANReplanFSMTestAccess::beginFinalArrivalWait(fsm);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::arrivalWaitContextValid(fsm));
  scan_planner::SCANReplanFSMTestAccess::setControllerArrivalReceived(fsm, true);
  scan_planner::SCANReplanFSMTestAccess::setReplanState(fsm);
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::ensureArrivalWaitContextValid(
      fsm, "test_state_changed"));
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::finalArrivalWaiting(fsm));
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::controllerArrivalReceived(fsm));
}

TEST(FsmArrivalWait, CloseWaitAlsoFreezesGoalContext)
{
  auto node = makeNode();
  scan_planner::SCANReplanFSM fsm;
  FsmNodeGuard guard{fsm};
  scan_planner::SCANReplanFSMTestAccess::setNode(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::prepareFinalGoalContext(fsm, node.get());
  scan_planner::SCANReplanFSMTestAccess::setReferenceEnd(fsm, 1.0);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 1.0);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);

  // 先经历一次同 goal_id 的 TF 位姿漂移。
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 1.08);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);
  EXPECT_NEAR(scan_planner::SCANReplanFSMTestAccess::goalContextX(fsm), 1.08, 1e-9);

  scan_planner::SCANReplanFSMTestAccess::setControllerArrivalReceived(fsm, true);
  scan_planner::SCANReplanFSMTestAccess::setCloseToGoalWait(fsm);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 1.20);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::closeToGoalWaiting(fsm));
  EXPECT_NEAR(scan_planner::SCANReplanFSMTestAccess::goalContextX(fsm), 1.08, 1e-9);
  EXPECT_TRUE(scan_planner::SCANReplanFSMTestAccess::controllerArrivalReceived(fsm));

  // 真正的参考目标换代同样必须结束 close 等待并清掉旧确认。
  scan_planner::SCANReplanFSMTestAccess::setReferenceEnd(fsm, 2.0);
  scan_planner::SCANReplanFSMTestAccess::setMissionGoal(fsm, 2.0);
  scan_planner::SCANReplanFSMTestAccess::refreshFinalGoalContext(fsm);
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::closeToGoalWaiting(fsm));
  EXPECT_FALSE(scan_planner::SCANReplanFSMTestAccess::controllerArrivalReceived(fsm));
  EXPECT_EQ(scan_planner::SCANReplanFSMTestAccess::goalContextSeq(fsm), 2u);
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
