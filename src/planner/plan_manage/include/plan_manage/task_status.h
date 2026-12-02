#ifndef PLAN_MANAGE_TASK_STATUS_H
#define PLAN_MANAGE_TASK_STATUS_H

#include <string>

namespace scan_planner
{
// /local_planner/status 的"任务生命周期"状态。
//   · 只由事件驱动迁移，不做任何时间推断；
//   · 能自恢复的故障（碰撞急停 / TF 短暂缺失 / 目标降级……）**不**升级成这里的状态，
//     只体现为 running + JSON 的 problem:true；
//   · 判定顺序集中在 computeTaskState()，本文件是纯函数，可直接单测。
enum class TaskState
{
  Idle,        // 无任务 / 已到达（goal_reached 之后）
  Running,     // 有目标、未到达、未失败
  GoalReached, // 到达（单发一帧）
  Stopped,     // 外部 pause 挂起（且确有任务）
  Failed,      // 任务终结且未成功（单发一帧）
  Error        // 进程内终态（必须重启节点）
};

// 状态名（与话题 JSON 的 state 字段一致）。
//   注意 stopped 的名字可由参数 fsm.status_name_paused 覆盖，此时由调用方替换。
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
  case TaskState::Stopped:
    return "stopped";
  case TaskState::Failed:
    return "failed";
  case TaskState::Error:
    return "error";
  }
  return "idle";
}

// 单发状态：只上报一帧，下一拍回落 idle，因此不参与 1Hz 心跳。
inline bool taskStateIsSingleShot(TaskState state)
{
  return state == TaskState::GoalReached || state == TaskState::Failed;
}

// updatePlannerStatus() 的全部输入。
//   与时间相关的部分（0.2/0.3m 滞回、1s 去抖）由 FSM 先算成布尔量，
//   这里只回答"同一时刻该报哪个状态"，因此是纯函数、可单测。
struct TaskStatusInput
{
  // 进程内终态（连停车轨迹都分配失败）
  bool fatal = false;
  // /mission/control = pause
  bool externally_stopped = false;
  // 确有任务目标（status_have_goal_）
  bool has_task = false;
  // 已判定"任务失败终结"、等待上报（单发）
  bool task_failed = false;
  // goal_reached 已经发过一次（status_is_stop_）
  bool reached = false;
  // 目标已换算到 world 系（status_target_valid_）
  bool target_valid = false;
  // 到达候选已保持满 status_stop_debounce_
  bool arrival_debounce_done = false;
};

// 判定顺序（命中即返回）：
//   ① error   进程内终态
//   ② failed  单发失败事件：必须先于一切稳定态。failed 一定 has_task==false，
//              与 stopped 互斥；若排在"无任务 pause"之后会被吞成 idle。
//   ③ stopped 外部暂停，且确有任务；无任务的 pause 维持 idle（任务还没开始）
//   ④ idle    无任务目标
//   ⑤ idle    已到达（goal_reached 已发过一次）
//   ⑥ running 目标尚未换算到 world 系（mode3 刚收到路径、参考 TF 未就绪）
//   ⑦ goal_reached / running  到达判定（去抖未满时保持 running）
inline TaskState computeTaskState(const TaskStatusInput &in)
{
  if (in.fatal)
    return TaskState::Error;
  if (in.task_failed)
    return TaskState::Failed;
  if (in.externally_stopped)
    return in.has_task ? TaskState::Stopped : TaskState::Idle;
  if (!in.has_task)
    return TaskState::Idle;
  if (in.reached)
    return TaskState::Idle;
  if (!in.target_valid)
    return TaskState::Running;
  return in.arrival_debounce_done ? TaskState::GoalReached : TaskState::Running;
}

// "有问题但可自恢复"的判定：只用于 JSON 的 problem / problem_since_s 字段，
//   **不参与**状态判定（能自恢复的故障不该升级成 failed/error）。任一成立即为 true：
//     · 短周期规划失败计数非零；
//     · 重试退避中（plan_retry_fails_ > 0，含 resume 重建重试）；
//     · resume 后目标尚未重建出来、正在重试；
//     · 已发 /goal_3d、正在等 /global_path（方案 A 的等待态）；
//     · 处于急停。
inline bool isRecoverableProblem(bool replan_fail_active, bool retry_active,
                                 bool resume_rebuild_pending, bool emergency_stop,
                                 bool global_replan_waiting = false)
{
  return replan_fail_active || retry_active || resume_rebuild_pending || emergency_stop ||
         global_replan_waiting;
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
