#include <gtest/gtest.h>

#include <string>

#include "plan_manage/task_status.h"

using scan_planner::computeTaskState;
using scan_planner::isRecoverableProblem;
using scan_planner::statusNeedsPublish;
using scan_planner::TaskState;
using scan_planner::TaskStatusInput;
using scan_planner::taskStateIsSingleShot;
using scan_planner::taskStateName;

namespace
{
// 正常执行中的一个任务：有目标、目标已换算、未到达
TaskStatusInput runningTask()
{
  TaskStatusInput in;
  in.has_task = true;
  in.target_valid = true;
  return in;
}
}  // namespace

TEST(TaskStatus, NamesAndSingleShot)
{
  EXPECT_STREQ(taskStateName(TaskState::Idle), "idle");
  EXPECT_STREQ(taskStateName(TaskState::Running), "running");
  EXPECT_STREQ(taskStateName(TaskState::GoalReached), "goal_reached");
  EXPECT_STREQ(taskStateName(TaskState::Paused), "pause");
  EXPECT_STREQ(taskStateName(TaskState::Failed), "failed");
  EXPECT_STREQ(taskStateName(TaskState::Canceled), "cancel");
  EXPECT_STREQ(taskStateName(TaskState::Error), "error");

  // 单发事件不参与心跳；稳定态参与
  EXPECT_TRUE(taskStateIsSingleShot(TaskState::GoalReached));
  EXPECT_TRUE(taskStateIsSingleShot(TaskState::Failed));
  EXPECT_TRUE(taskStateIsSingleShot(TaskState::Canceled));
  EXPECT_FALSE(taskStateIsSingleShot(TaskState::Idle));
  EXPECT_FALSE(taskStateIsSingleShot(TaskState::Running));
  EXPECT_FALSE(taskStateIsSingleShot(TaskState::Paused));
  EXPECT_FALSE(taskStateIsSingleShot(TaskState::Error));
}

TEST(TaskStatus, NoTaskIsIdle)
{
  TaskStatusInput in;
  EXPECT_EQ(computeTaskState(in), TaskState::Idle);
  // 无任务时目标是否有效、是否到达都无关紧要
  in.target_valid = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Idle);
  in.reached = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Idle);
}

TEST(TaskStatus, RunningTask)
{
  EXPECT_EQ(computeTaskState(runningTask()), TaskState::Running);
  // 尚未收到控制器到达确认 → 仍是 running（不提前报 goal_reached）
  TaskStatusInput in = runningTask();
  EXPECT_EQ(computeTaskState(in), TaskState::Running);
  // 控制器确认最终到达 → goal_reached（单发）
  in.arrival_confirmed = true;
  EXPECT_EQ(computeTaskState(in), TaskState::GoalReached);
}

TEST(TaskStatus, ReachedFallsBackToIdle)
{
  TaskStatusInput in = runningTask();
  in.reached = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Idle);
}

TEST(TaskStatus, TargetNotConvertedYetIsRunning)
{
  // mode3 刚收到参考路径、参考 TF 还没就绪：目标不可信，只能报 running，
  //   不能拿陈旧 end_pt_ 做到达判定（否则会在旧目标附近误报 goal_reached）。
  TaskStatusInput in = runningTask();
  in.target_valid = false;
  EXPECT_EQ(computeTaskState(in), TaskState::Running);
  // 即使确认标志意外残留，也不该报到达
  in.arrival_confirmed = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Running);
}

TEST(TaskStatus, PauseNeedsAnActiveTask)
{
  // 任务进行中按 pause → stopped
  TaskStatusInput in = runningTask();
  in.externally_stopped = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Paused);

  // idle 时按 pause → 维持 idle，不产生 stopped
  TaskStatusInput idle;
  idle.externally_stopped = true;
  EXPECT_EQ(computeTaskState(idle), TaskState::Idle);
}

TEST(TaskStatus, FatalOverridesEverything)
{
  TaskStatusInput in = runningTask();
  in.fatal = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Error);

  // 连 stopped / failed 也能被覆盖
  in.externally_stopped = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Error);
  in.task_failed = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Error);
}

// 回归：failed 曾被"无任务时 pause → idle"吞掉（原实现把 ②' 排在 ③ 之前）。
//   abandonMission 之后 status_have_goal_ 一定是 false，若此时 externally_stopped_
//   仍为 true，失败事件就会丢失。
TEST(TaskStatus, FailedIsNotSwallowedByIdlePause)
{
  TaskStatusInput in;
  in.task_failed = true;
  in.has_task = false;
  in.externally_stopped = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Failed);

  // 有任务时的 pause 与 failed 互斥，二者不会同时出现；真同时出现时也以 failed 为准
  in.has_task = true;
  in.externally_stopped = false;
  EXPECT_EQ(computeTaskState(in), TaskState::Failed);
}

TEST(TaskStatus, FailedBeforeReached)
{
  // 到达与失败不会同时发生，但失败必须优先，避免"已到达"把失败掩盖
  TaskStatusInput in = runningTask();
  in.reached = true;
  in.task_failed = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Failed);
}

TEST(TaskStatus, CanceledOutranksPausedAndIdle)
{
  TaskStatusInput in;
  in.task_canceled = true;
  // cancel 清理任务后通常 has_task=false，仍必须先报 cancel 而不是 idle。
  EXPECT_EQ(computeTaskState(in), TaskState::Canceled);

  in.has_task = true;
  in.externally_stopped = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Canceled);

  // failed 的既有优先语义不变；正常流程下 cancel 会先清掉 failed 标记。
  in.task_failed = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Failed);
}

TEST(TaskStatusPublish, TransitionPublishesImmediately)
{
  // 状态变化 → 立即发，与心跳无关
  EXPECT_TRUE(statusNeedsPublish("running", "idle", false, false));
  EXPECT_TRUE(statusNeedsPublish("pause", "running", false, false));
}

TEST(TaskStatusPublish, HeartbeatOnlyForStableStates)
{
  // 同状态：稳定态按心跳重发
  EXPECT_FALSE(statusNeedsPublish("running", "running", false, false));
  EXPECT_TRUE(statusNeedsPublish("running", "running", false, true));
  EXPECT_TRUE(statusNeedsPublish("idle", "idle", false, true));
  // 同状态：单发事件永不心跳（否则 goal_reached / failed 会被重复上报）
  EXPECT_FALSE(statusNeedsPublish("failed", "failed", true, true));
  EXPECT_FALSE(statusNeedsPublish("failed", "failed", true, false));
  // 单发状态再次出现（不同名）仍要发
  EXPECT_TRUE(statusNeedsPublish("failed", "idle", true, false));
}

// resume 后"目标还没重建出来、正在重试"：任务仍在且目标未换算 → 必须报 running，
//   不能因为"暂时没有目标"就掉成 idle，更不能在 resume 里直接判 failed。
TEST(TaskStatus, ResumeRebuildRetryStaysRunning)
{
  TaskStatusInput in;
  in.has_task = true;        // armPlannerStatus() 已把任务放回 running
  in.target_valid = false;   // 重建没成功，end_pt_ 不可信
  EXPECT_EQ(computeTaskState(in), TaskState::Running);

  // 重建成功（目标换算完成）后依旧 running，直到控制器确认到达
  in.target_valid = true;
  EXPECT_EQ(computeTaskState(in), TaskState::Running);
  in.arrival_confirmed = true;
  EXPECT_EQ(computeTaskState(in), TaskState::GoalReached);
}

TEST(TaskStatusAvailability, RecoverableProblemTruthTable)
{
  // 无任何故障
  EXPECT_FALSE(isRecoverableProblem(false, false, false));
  // 任一成立即为问题（只影响 JSON 的 problem / problem_since_s）
  EXPECT_TRUE(isRecoverableProblem(true, false, false));   // 短周期失败计数
  EXPECT_TRUE(isRecoverableProblem(false, true, false));   // resume 待重建
  EXPECT_TRUE(isRecoverableProblem(false, false, true));   // 急停
  EXPECT_TRUE(isRecoverableProblem(true, true, true));
}
