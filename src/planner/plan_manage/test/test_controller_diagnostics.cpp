#include <gtest/gtest.h>

#include <string>

#include "plan_manage/controller_diagnostics.h"

namespace
{
using scan_planner::ControllerDiagnostic;
using scan_planner::controllerDiagnosticsJson;

TEST(ControllerDiagnostics, SerializesControlState)
{
  ControllerDiagnostic d;
  d.stamp = 1796700000.5;
  d.state = "heading_freeze";
  d.final_arrival_policy = "legacy_3099824";
  d.traj_id = 7;
  d.receive_traj = true;
  d.have_odom = true;
  d.motion_enabled = true;
  d.paused = false;
  d.execution_frozen = true;
  d.traj_duration = 12.5;
  d.exec_time = 1.25;
  d.t_proj = 1.0;
  d.lead = 0.25;
  d.pos_error = 0.12;
  d.yaw_error = 0.8;
  d.desired_yaw = 1.2;
  d.odom_yaw = 0.4;
  d.cmd_vx = 0.0;
  d.cmd_vy = 0.0;
  d.cmd_wz = 0.9;
  d.odom_speed = 0.02;
  d.runtime_speed_limit = 0.5;
  d.heading_error_threshold = 0.8;
  d.goal_valid = true;
  d.goal_id = 42;
  d.final_approach = true;
  d.final_target_locked = true;
  d.final_arrived = true;
  d.final_segment = true;
  d.final_traj_complete = true;
  d.goal_error = 0.04;

  const std::string json = controllerDiagnosticsJson(d);
  EXPECT_NE(json.find("\"schema_version\":1"), std::string::npos);
  EXPECT_NE(json.find("\"state\":\"heading_freeze\""), std::string::npos);
  EXPECT_NE(json.find("\"final_arrival_policy\":\"legacy_3099824\""), std::string::npos);
  EXPECT_NE(json.find("\"traj_id\":7"), std::string::npos);
  EXPECT_NE(json.find("\"receive_traj\":true"), std::string::npos);
  EXPECT_NE(json.find("\"execution_frozen\":true"), std::string::npos);
  EXPECT_NE(json.find("\"cmd_wz\":0.900"), std::string::npos);
  EXPECT_NE(json.find("\"yaw_error\":0.800"), std::string::npos);
  EXPECT_NE(json.find("\"goal_valid\":true"), std::string::npos);
  EXPECT_NE(json.find("\"goal_id\":42"), std::string::npos);
  EXPECT_NE(json.find("\"final_approach\":true"), std::string::npos);
  EXPECT_NE(json.find("\"final_target_locked\":true"), std::string::npos);
  EXPECT_NE(json.find("\"final_arrived\":true"), std::string::npos);
  EXPECT_NE(json.find("\"final_segment\":true"), std::string::npos);
  EXPECT_NE(json.find("\"final_traj_complete\":true"), std::string::npos);
  EXPECT_NE(json.find("\"goal_error\":0.040"), std::string::npos);
  EXPECT_EQ(json.back(), '}');
}

TEST(ControllerDiagnostics, SerializesIdleState)
{
  ControllerDiagnostic d;
  d.state = "no_traj";
  d.receive_traj = false;
  d.motion_enabled = false;
  const std::string json = controllerDiagnosticsJson(d);
  EXPECT_NE(json.find("\"state\":\"no_traj\""), std::string::npos);
  EXPECT_NE(json.find("\"receive_traj\":false"), std::string::npos);
  EXPECT_NE(json.find("\"motion_enabled\":false"), std::string::npos);
  EXPECT_NE(json.find("\"execution_frozen\":false"), std::string::npos);
}

} // namespace
