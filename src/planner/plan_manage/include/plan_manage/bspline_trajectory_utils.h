// ============================================================================
// 文件：include/plan_manage/bspline_trajectory_utils.h
//
// 【这个文件是干什么的】
//   把内部精确表示的 B 样条轨迹，转换成 ROS 2 标准消息
//   trajectory_msgs/msg/MultiDOFJointTrajectory：
//     · 按时间采样位置 / 速度 / 加速度；
//     · header.stamp = 轨迹起始时刻，point.time_from_start = 相对时间；
//     · 姿态只填 yaw（由速度水平方向确定；速度过小时沿用上一个 yaw）。
//
// 【为什么需要】
//   planning/bspline 是自定义消息（order/knots/pos_pts），其它前端必须依赖
//   本仓库的 scan_planner_msgs 才能解析。这个函数生成标准采样轨迹，任何
//   ROS 2 工具（Foxglove、rclpy、rosbag、录包分析）都能直接消费。
//
// 【注意】
//   这是“采样表示”，不是精确样条。采样周期默认 0.05 s，C² 样条上的插值误差
//   在毫米级；需要精确求值时仍应使用 planning/bspline。
// ============================================================================
#ifndef PLAN_MANAGE_BSPLINE_TRAJECTORY_UTILS_H
#define PLAN_MANAGE_BSPLINE_TRAJECTORY_UTILS_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include <Eigen/Eigen>

#include <builtin_interfaces/msg/duration.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include <bspline_opt/uniform_bspline.h>

namespace scan_planner
{
// 秒 -> builtin_interfaces/Duration（负数按 0 处理，nanosec 归一化）。
inline builtin_interfaces::msg::Duration secondsToDuration(double seconds)
{
  builtin_interfaces::msg::Duration duration;
  if (!std::isfinite(seconds) || seconds <= 0.0)
    return duration;
  duration.sec = static_cast<int32_t>(std::floor(seconds));
  duration.nanosec = static_cast<uint32_t>(
      std::llround((seconds - static_cast<double>(duration.sec)) * 1e9));
  if (duration.nanosec >= 1000000000u)
  {
    duration.sec += 1;
    duration.nanosec = 0;
  }
  return duration;
}

// 把一条位置 B 样条采样成标准多自由度轨迹。
//   position_traj : 内部的三次 B 样条（按秒求值）
//   start_time    : 轨迹起始时刻（header.stamp）
//   frame_id      : 坐标系（通常是 world）
//   sample_dt     : 采样周期(s)，<=0 时取 0.05
// 返回的消息保证：points 非空、time_from_start 单调、最后一个点落在轨迹末端。
inline trajectory_msgs::msg::MultiDOFJointTrajectory buildBsplineTrajectory(
    const UniformBspline &position_traj,
    const builtin_interfaces::msg::Time &start_time,
    const std::string &frame_id,
    double sample_dt)
{
  trajectory_msgs::msg::MultiDOFJointTrajectory msg;
  msg.header.stamp = start_time;
  msg.header.frame_id = frame_id;
  msg.joint_names = {"base"};

  UniformBspline traj = position_traj;
  const double duration = std::max(0.0, traj.getTimeSum());
  if (!(sample_dt > 1e-3))
    sample_dt = 0.05;

  UniformBspline velocity_traj = traj.getDerivative();
  UniformBspline acceleration_traj = velocity_traj.getDerivative();

  double last_yaw = 0.0;
  auto append_point = [&](double t) {
    const double tc = std::min(std::max(t, 0.0), duration);
    Eigen::VectorXd position = traj.evaluateDeBoorT(tc);
    Eigen::VectorXd velocity = velocity_traj.evaluateDeBoorT(tc);
    Eigen::VectorXd acceleration = acceleration_traj.evaluateDeBoorT(tc);
    // 退化轨迹（默认构造/节点向量非法）会返回空向量，这里补零避免越界。
    if (position.size() < 3)
      position = Eigen::VectorXd::Zero(3);
    if (velocity.size() < 3)
      velocity = Eigen::VectorXd::Zero(3);
    if (acceleration.size() < 3)
      acceleration = Eigen::VectorXd::Zero(3);

    // yaw：用速度的水平方向；几乎静止时沿用上一个采样点的朝向。
    const double horizontal_speed = std::hypot(velocity(0), velocity(1));
    if (horizontal_speed > 0.05)
      last_yaw = std::atan2(velocity(1), velocity(0));

    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint point;

    geometry_msgs::msg::Transform transform;
    transform.translation.x = position(0);
    transform.translation.y = position(1);
    transform.translation.z = position(2);
    transform.rotation.x = 0.0;
    transform.rotation.y = 0.0;
    transform.rotation.z = std::sin(0.5 * last_yaw);
    transform.rotation.w = std::cos(0.5 * last_yaw);
    point.transforms.push_back(transform);

    geometry_msgs::msg::Twist velocity_msg;
    velocity_msg.linear.x = velocity(0);
    velocity_msg.linear.y = velocity(1);
    velocity_msg.linear.z = velocity(2);
    point.velocities.push_back(velocity_msg);

    geometry_msgs::msg::Twist acceleration_msg;
    acceleration_msg.linear.x = acceleration(0);
    acceleration_msg.linear.y = acceleration(1);
    acceleration_msg.linear.z = acceleration(2);
    point.accelerations.push_back(acceleration_msg);

    point.time_from_start = secondsToDuration(tc);
    msg.points.push_back(point);
  };

  if (duration <= 1e-9)
  {
    append_point(0.0);
    return msg;
  }

  for (double t = 0.0; t < duration - 1e-9; t += sample_dt)
    append_point(t);
  // 保证末端一定被采到（不做时间外插）。
  append_point(duration);
  return msg;
}

}  // namespace scan_planner

#endif  // PLAN_MANAGE_BSPLINE_TRAJECTORY_UTILS_H
