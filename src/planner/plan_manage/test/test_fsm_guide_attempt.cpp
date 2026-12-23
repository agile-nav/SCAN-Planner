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
// ============================================================================
#include <gtest/gtest.h>

#include <memory>
#include <string>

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
    fsm.changeFSMExecState(SCANReplanFSM::GEN_NEW_TRAJ, trigger);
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
  static void setFinalArrivalWait(SCANReplanFSM &fsm)
  {
    fsm.final_arrival_waiting_ = true;
    fsm.final_arrival_goal_id_ = fsm.goal_context_seq_;
    fsm.final_arrival_goal_ = fsm.goal_context_goal_;
  }
  static bool finalArrivalWaiting(const SCANReplanFSM &fsm)
  {
    return fsm.final_arrival_waiting_;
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

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
