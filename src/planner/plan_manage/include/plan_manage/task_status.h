#ifndef PLAN_MANAGE_TASK_STATUS_H
#define PLAN_MANAGE_TASK_STATUS_H

#include <deque>
#include <string>

namespace scan_planner
{
// /local_planner/status 的"任务生命周期"状态。
//   · 只由任务事件驱动迁移，不做时间推断，也不在每拍根据分散标志重新计算；
//   · 能自恢复的故障（碰撞急停 / TF 短暂缺失 / 目标降级……）**不**升级成这里的状态，
//     只体现为 running + JSON 的 problem:true。
enum class TaskState
{
  Idle,        // 无任务 / 任务结束并清理完成
  Running,     // 有任务、未暂停、未到达、未失败
  GoalReached, // 到达（单发一帧）
  Paused,      // 外部 pause 挂起（且确有任务）
  Failed,      // 任务终结且未成功（单发一帧）
  Canceled,    // 外部 cancel 终止当前任务（单发一帧）
  Error        // 进程内终态（必须重启节点）
};

// 状态名（与话题 JSON 的 state 字段一致）。
//   注意 pause 的名字可由参数 fsm.status_name_paused 覆盖，此时由调用方替换。
inline const char *taskStateName(TaskState state)
{
  switch (state)
  {
  case TaskState::Idle:
    return "idle";
  case TaskState::Running:
    return "running";
  case TaskState::GoalReached:
    return "goal_reached";
  case TaskState::Paused:
    return "pause";
  case TaskState::Failed:
    return "failed";
  case TaskState::Canceled:
    return "cancel";
  case TaskState::Error:
    return "error";
  }
  return "idle";
}

// 单发状态：只上报一帧，随后立即补发 idle（发布失败时下一个非 idle/error 状态前先补），
//   因此不参与 1Hz 心跳。
inline bool taskStateIsSingleShot(TaskState state)
{
  return state == TaskState::GoalReached || state == TaskState::Failed ||
         state == TaskState::Canceled;
}

// 会改变任务生命周期的任务事件。
//   稳定状态可以由事件直接得到；goal/failed/cancel 的输出包含"单发帧 + idle"两帧。
enum class TaskStatusEvent
{
  TargetStarted,   // 目标/路径被正式接管
  PauseEntered,    // 外部暂停被接受
  ResumeEntered,   // 外部恢复被接受
  GoalCompleted,   // 到达并清理完成
  CancelCompleted, // 取消并清理完成
  MissionFailed,   // 任务失败并清理完成
  Fatal            // 致命错误（终态）
};

// 任务状态跟踪器。
//   · state() 保存事件的最终稳定状态（单发事件之后是 Idle）；
//   · 事件产生待发布帧队列；goal/failed/cancel 依次产生"事件帧 + idle"；
//   · 只有帧发布成功后才从队列移除，发布失败由下一拍重试；
//   · 心跳只在队列为空时按当前稳定状态发布；
//   · Fatal 清空所有待发布帧并只保留 error，error 后不再接受任何事件。
//   · 事件由操作/FSM 终态转换产生，状态判断不读取任何外部标志。
class TaskStatusTracker
{
public:
  TaskState state() const { return state_; }

  // 是否存在可控制的活动任务。
  bool hasActiveTask() const
  {
    return state_ == TaskState::Running || state_ == TaskState::Paused;
  }

  bool hasPendingFrame() const
  {
    return error_frame_pending_ || !pending_frames_.empty();
  }

  TaskState nextPendingFrame() const
  {
    if (error_frame_pending_)
      return TaskState::Error;
    return pending_frames_.front();
  }

  // 一帧已成功发布：从待发布队列中消费。
  void onFramePublished()
  {
    if (error_frame_pending_)
    {
      error_frame_pending_ = false;
      return;
    }
    if (!pending_frames_.empty())
      pending_frames_.pop_front();
  }

  void post(TaskStatusEvent event)
  {
    switch (event)
    {
    case TaskStatusEvent::Fatal:
      // error 优先级最高：中断尚未完成的单发/idle 序列，直接进入终态。
      //   使用独立布尔帧而不是向 deque push，避免致命内存错误路径再次分配。
      if (state_ == TaskState::Error)
        return;
      state_ = TaskState::Error;
      pending_frames_.clear();
      error_frame_pending_ = true;
      return;

    case TaskStatusEvent::TargetStarted:
      if (state_ == TaskState::Idle)
      {
        state_ = TaskState::Running;
        pending_frames_.push_back(TaskState::Running);
      }
      // 已在 running 时是新目标/重新规划：稳定状态不变，不额外发帧；
      // 暂停期间目标被接管也不能改变 pause 语义。
      return;

    case TaskStatusEvent::PauseEntered:
      if (state_ == TaskState::Running)
      {
        state_ = TaskState::Paused;
        pending_frames_.push_back(TaskState::Paused);
      }
      return;

    case TaskStatusEvent::ResumeEntered:
      if (state_ == TaskState::Paused)
      {
        state_ = TaskState::Running;
        pending_frames_.push_back(TaskState::Running);
      }
      return;

    case TaskStatusEvent::GoalCompleted:
      if (state_ == TaskState::Running)
      {
        state_ = TaskState::Idle;
        pending_frames_.push_back(TaskState::GoalReached);
        pending_frames_.push_back(TaskState::Idle);
      }
      return;

    case TaskStatusEvent::CancelCompleted:
      if (state_ == TaskState::Running || state_ == TaskState::Paused)
      {
        state_ = TaskState::Idle;
        pending_frames_.push_back(TaskState::Canceled);
        pending_frames_.push_back(TaskState::Idle);
      }
      return;

    case TaskStatusEvent::MissionFailed:
      if (state_ == TaskState::Running || state_ == TaskState::Paused)
      {
        state_ = TaskState::Idle;
        pending_frames_.push_back(TaskState::Failed);
        pending_frames_.push_back(TaskState::Idle);
      }
      return;
    }
  }

private:
  TaskState state_{TaskState::Idle};
  std::deque<TaskState> pending_frames_;
  bool error_frame_pending_{false};
};

// "有问题但可自恢复"的判定：只用于 JSON 的 problem / problem_since_s 字段，
//   **不参与**状态判定（能自恢复的故障不该升级成 failed/error）。任一成立即为 true：
//     · 短周期规划失败计数非零；
//     · resume 后目标尚未重建出来、正在重试；
//     · 处于急停。
inline bool isRecoverableProblem(bool replan_fail_active,
                                 bool resume_rebuild_pending, bool emergency_stop)
{
  return replan_fail_active || resume_rebuild_pending || emergency_stop;
}

// 是否需要发布：状态变化立即发；同状态只有非单发状态才按 1Hz 心跳重发。
//   last_published 必须是"门控后实际发出去的名字"，否则会被误判成切换并刷屏。
inline bool statusNeedsPublish(const std::string &name, const std::string &last_published,
                               bool single_shot, bool heartbeat_due)
{
  if (name != last_published)
    return true;
  return !single_shot && heartbeat_due;
}
}  // namespace scan_planner

#endif  // PLAN_MANAGE_TASK_STATUS_H
