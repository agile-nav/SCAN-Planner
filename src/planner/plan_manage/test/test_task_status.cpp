#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "plan_manage/task_status.h"

using scan_planner::isRecoverableProblem;
using scan_planner::statusNeedsPublish;
using scan_planner::TaskState;
using scan_planner::TaskStatusEvent;
using scan_planner::TaskStatusTracker;
using scan_planner::taskStateIsSingleShot;
using scan_planner::taskStateName;

namespace
{
std::vector<TaskState> takePendingFrames(TaskStatusTracker &tracker)
{
  std::vector<TaskState> frames;
  while (tracker.hasPendingFrame())
  {
    frames.push_back(tracker.nextPendingFrame());
    tracker.onFramePublished();
  }
  return frames;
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

  EXPECT_TRUE(taskStateIsSingleShot(TaskState::GoalReached));
  EXPECT_TRUE(taskStateIsSingleShot(TaskState::Failed));
  EXPECT_TRUE(taskStateIsSingleShot(TaskState::Canceled));
  EXPECT_FALSE(taskStateIsSingleShot(TaskState::Idle));
  EXPECT_FALSE(taskStateIsSingleShot(TaskState::Running));
  EXPECT_FALSE(taskStateIsSingleShot(TaskState::Paused));
  EXPECT_FALSE(taskStateIsSingleShot(TaskState::Error));
}

TEST(TaskStatusTracker, StartsIdleWithNoPendingFrame)
{
  TaskStatusTracker tracker;
  EXPECT_EQ(tracker.state(), TaskState::Idle);
  EXPECT_FALSE(tracker.hasActiveTask());
  EXPECT_FALSE(tracker.hasPendingFrame());
}

TEST(TaskStatusTracker, TargetStartedFromIdleGoesRunning)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  EXPECT_EQ(tracker.state(), TaskState::Running);
  EXPECT_TRUE(tracker.hasActiveTask());

  const std::vector<TaskState> frames = takePendingFrames(tracker);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0], TaskState::Running);
  EXPECT_FALSE(tracker.hasPendingFrame());
}

TEST(TaskStatusTracker, RetargetingWhileRunningDoesNotDuplicateFrames)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  takePendingFrames(tracker);

  tracker.post(TaskStatusEvent::TargetStarted);
  EXPECT_EQ(tracker.state(), TaskState::Running);
  EXPECT_FALSE(tracker.hasPendingFrame());
}

TEST(TaskStatusTracker, PauseAndResume)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  takePendingFrames(tracker);

  tracker.post(TaskStatusEvent::PauseEntered);
  EXPECT_EQ(tracker.state(), TaskState::Paused);
  EXPECT_TRUE(tracker.hasActiveTask());
  std::vector<TaskState> frames = takePendingFrames(tracker);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0], TaskState::Paused);

  tracker.post(TaskStatusEvent::ResumeEntered);
  EXPECT_EQ(tracker.state(), TaskState::Running);
  frames = takePendingFrames(tracker);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0], TaskState::Running);
}

TEST(TaskStatusTracker, PauseRequiresActivity)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::PauseEntered);
  EXPECT_EQ(tracker.state(), TaskState::Idle);
  EXPECT_FALSE(tracker.hasPendingFrame());

  tracker.post(TaskStatusEvent::ResumeEntered);
  EXPECT_EQ(tracker.state(), TaskState::Idle);
  EXPECT_FALSE(tracker.hasPendingFrame());
}

TEST(TaskStatusTracker, TargetStartedWhilePausedKeepsPause)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  takePendingFrames(tracker);
  tracker.post(TaskStatusEvent::PauseEntered);
  takePendingFrames(tracker);

  tracker.post(TaskStatusEvent::TargetStarted);
  EXPECT_EQ(tracker.state(), TaskState::Paused);
  EXPECT_FALSE(tracker.hasPendingFrame());

  tracker.post(TaskStatusEvent::ResumeEntered);
  takePendingFrames(tracker);
  EXPECT_EQ(tracker.state(), TaskState::Running);
}

TEST(TaskStatusTracker, GoalCompletionEmitsEventThenIdle)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  takePendingFrames(tracker);

  tracker.post(TaskStatusEvent::GoalCompleted);
  EXPECT_EQ(tracker.state(), TaskState::Idle);
  EXPECT_FALSE(tracker.hasActiveTask());

  const std::vector<TaskState> frames = takePendingFrames(tracker);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0], TaskState::GoalReached);
  EXPECT_EQ(frames[1], TaskState::Idle);
}

TEST(TaskStatusTracker, NewTaskCannotSkipIdleAfterCompletion)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  takePendingFrames(tracker);

  tracker.post(TaskStatusEvent::CancelCompleted);
  tracker.post(TaskStatusEvent::TargetStarted);
  EXPECT_EQ(tracker.state(), TaskState::Running);

  const std::vector<TaskState> frames = takePendingFrames(tracker);
  ASSERT_EQ(frames.size(), 3u);
  EXPECT_EQ(frames[0], TaskState::Canceled);
  EXPECT_EQ(frames[1], TaskState::Idle);
  EXPECT_EQ(frames[2], TaskState::Running);
}

TEST(TaskStatusTracker, CancelCompletionFromRunningAndPaused)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  takePendingFrames(tracker);
  tracker.post(TaskStatusEvent::CancelCompleted);
  EXPECT_EQ(tracker.state(), TaskState::Idle);
  std::vector<TaskState> frames = takePendingFrames(tracker);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0], TaskState::Canceled);
  EXPECT_EQ(frames[1], TaskState::Idle);

  tracker = TaskStatusTracker();
  tracker.post(TaskStatusEvent::TargetStarted);
  takePendingFrames(tracker);
  tracker.post(TaskStatusEvent::PauseEntered);
  takePendingFrames(tracker);
  tracker.post(TaskStatusEvent::CancelCompleted);
  EXPECT_EQ(tracker.state(), TaskState::Idle);
  frames = takePendingFrames(tracker);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0], TaskState::Canceled);
  EXPECT_EQ(frames[1], TaskState::Idle);
}

TEST(TaskStatusTracker, FailureCompletionEmitsFailedThenIdle)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  takePendingFrames(tracker);
  tracker.post(TaskStatusEvent::MissionFailed);
  EXPECT_EQ(tracker.state(), TaskState::Idle);

  const std::vector<TaskState> frames = takePendingFrames(tracker);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0], TaskState::Failed);
  EXPECT_EQ(frames[1], TaskState::Idle);
}

TEST(TaskStatusTracker, GoalCompletionIgnoredWhilePaused)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  takePendingFrames(tracker);
  tracker.post(TaskStatusEvent::PauseEntered);
  takePendingFrames(tracker);

  tracker.post(TaskStatusEvent::GoalCompleted);
  EXPECT_EQ(tracker.state(), TaskState::Paused);
  EXPECT_FALSE(tracker.hasPendingFrame());
}

TEST(TaskStatusTracker, FatalOverridesPendingFramesAndIsTerminal)
{
  TaskStatusTracker tracker;
  tracker.post(TaskStatusEvent::TargetStarted);
  tracker.post(TaskStatusEvent::GoalCompleted);
  EXPECT_TRUE(tracker.hasPendingFrame());

  tracker.post(TaskStatusEvent::Fatal);
  EXPECT_EQ(tracker.state(), TaskState::Error);
  EXPECT_FALSE(tracker.hasActiveTask());
  std::vector<TaskState> frames = takePendingFrames(tracker);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0], TaskState::Error);

  tracker.post(TaskStatusEvent::TargetStarted);
  tracker.post(TaskStatusEvent::Fatal);
  EXPECT_EQ(tracker.state(), TaskState::Error);
  EXPECT_FALSE(tracker.hasPendingFrame());
}

TEST(TaskStatusPublish, TransitionPublishesImmediately)
{
  EXPECT_TRUE(statusNeedsPublish("running", "idle", false, false));
  EXPECT_TRUE(statusNeedsPublish("pause", "running", false, false));
}

TEST(TaskStatusPublish, HeartbeatOnlyForStableStates)
{
  EXPECT_FALSE(statusNeedsPublish("running", "running", false, false));
  EXPECT_TRUE(statusNeedsPublish("running", "running", false, true));
  EXPECT_TRUE(statusNeedsPublish("idle", "idle", false, true));
  EXPECT_FALSE(statusNeedsPublish("failed", "failed", true, true));
  EXPECT_FALSE(statusNeedsPublish("failed", "failed", true, false));
  EXPECT_TRUE(statusNeedsPublish("failed", "idle", true, false));
}

TEST(TaskStatusAvailability, RecoverableProblemTruthTable)
{
  EXPECT_FALSE(isRecoverableProblem(false, false, false));
  EXPECT_TRUE(isRecoverableProblem(true, false, false));
  EXPECT_TRUE(isRecoverableProblem(false, true, false));
  EXPECT_TRUE(isRecoverableProblem(false, false, true));
  EXPECT_TRUE(isRecoverableProblem(true, true, true));
}
