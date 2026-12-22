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

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
