#ifndef PLAN_MANAGE_CONTROLLER_DIAGNOSTICS_H
#define PLAN_MANAGE_CONTROLLER_DIAGNOSTICS_H

// ============================================================================
// 文件：include/plan_manage/controller_diagnostics.h
//
// closed_loop_controller 的 1 Hz 诊断快照。
//   只负责“把当前控制状态序列化成 JSON”，不依赖 ROS、Eigen 或控制器类，
//   因此可以直接用 gtest 覆盖字段和格式。
//
// 这个文件是纯观测层：不参与 cmd_vel 计算，也不改变控制行为。
// ============================================================================
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>

namespace scan_planner
{

struct ControllerDiagnostic
{
  double stamp{0.0};
  std::string state{"init"};
  std::string final_arrival_policy{"current"};

  std::int64_t traj_id{0};
  bool receive_traj{false};
  bool have_odom{false};
  bool motion_enabled{false};
  bool paused{false};
  bool execution_frozen{false};

  double traj_duration{0.0};
  double exec_time{0.0};
  double t_proj{0.0};
  double lead{0.0};
  double pos_error{0.0};
  double yaw_error{0.0};
  double desired_yaw{0.0};
  double odom_yaw{0.0};
  double cmd_vx{0.0};
  double cmd_vy{0.0};
  double cmd_wz{0.0};
  double odom_speed{0.0};

  double runtime_speed_limit{0.0};
  double heading_error_threshold{0.0};
  bool goal_valid{false};
  std::uint64_t goal_id{0};
  std::uint64_t traj_goal_id{0};
  bool final_approach{false};
  bool final_target_locked{false};
  bool final_arrived{false};
  bool final_segment{false};
  bool final_traj_complete{false};
  double goal_error{0.0};
  bool fallback_stop_latched{false};
  double fallback_remaining_length{0.0};
  double fallback_required_stop_distance{0.0};
  double fallback_speed_used{0.0};
};

inline const char *controllerBool(bool value)
{
  return value ? "true" : "false";
}

// 生成单行 JSON。字段顺序固定，便于日志/回放工具做字符串匹配。
inline std::string controllerDiagnosticsJson(const ControllerDiagnostic &d)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(3);
  out << "{"
      << "\"schema_version\":1,"
      << "\"stamp\":" << d.stamp << ","
      << "\"state\":\"" << d.state << "\","
      << "\"final_arrival_policy\":\"" << d.final_arrival_policy << "\","
      << "\"traj_id\":" << d.traj_id << ","
      << "\"receive_traj\":" << controllerBool(d.receive_traj) << ","
      << "\"have_odom\":" << controllerBool(d.have_odom) << ","
      << "\"motion_enabled\":" << controllerBool(d.motion_enabled) << ","
      << "\"paused\":" << controllerBool(d.paused) << ","
      << "\"execution_frozen\":" << controllerBool(d.execution_frozen) << ","
      << "\"traj_duration\":" << d.traj_duration << ","
      << "\"exec_time\":" << d.exec_time << ","
      << "\"t_proj\":" << d.t_proj << ","
      << "\"lead\":" << d.lead << ","
      << "\"pos_error\":" << d.pos_error << ","
      << "\"yaw_error\":" << d.yaw_error << ","
      << "\"desired_yaw\":" << d.desired_yaw << ","
      << "\"odom_yaw\":" << d.odom_yaw << ","
      << "\"cmd_vx\":" << d.cmd_vx << ","
      << "\"cmd_vy\":" << d.cmd_vy << ","
      << "\"cmd_wz\":" << d.cmd_wz << ","
      << "\"odom_speed\":" << d.odom_speed << ","
      << "\"runtime_speed_limit\":" << d.runtime_speed_limit << ","
      << "\"heading_error_threshold\":" << d.heading_error_threshold << ","
      << "\"goal_valid\":" << controllerBool(d.goal_valid) << ","
      << "\"goal_id\":" << d.goal_id << ","
      << "\"final_approach\":" << controllerBool(d.final_approach) << ","
      << "\"final_target_locked\":" << controllerBool(d.final_target_locked) << ","
      << "\"final_arrived\":" << controllerBool(d.final_arrived) << ","
      << "\"final_segment\":" << controllerBool(d.final_segment) << ","
      << "\"final_traj_complete\":" << controllerBool(d.final_traj_complete) << ","
      << "\"goal_error\":" << d.goal_error << ","
      << "\"traj_goal_id\":" << d.traj_goal_id << ","
      << "\"fallback_stop_latched\":" << controllerBool(d.fallback_stop_latched) << ","
      << "\"fallback_remaining_length\":" << d.fallback_remaining_length << ","
      << "\"fallback_required_stop_distance\":" << d.fallback_required_stop_distance << ","
      << "\"fallback_speed_used\":" << d.fallback_speed_used
      << "}";
  return out.str();
}

} // namespace scan_planner

#endif // PLAN_MANAGE_CONTROLLER_DIAGNOSTICS_H
