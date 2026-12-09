// ============================================================================
// 文件：test/test_reference_frame_utils.cpp
//
// 【测什么】
//   include/plan_manage/reference_frame_utils.h 里四个纯函数：
//     referenceToWorld            TF 变换 → Eigen 等距变换
//     referenceTransformJumped    参考系跳变检测（水平/垂直/偏航分别判）
//     referenceTransformFresh     TF 新鲜度
//     referenceTfGraceExpired     缺失时长是否超过宽限
//
// 【怎么跑】
//   colcon test --packages-select scan_planner --ctest-args -R reference
// ============================================================================
#include <cmath>
#include <gtest/gtest.h>
#include <plan_manage/reference_frame_utils.h>

namespace
{
// 小工具：造一个只有平面平移 + 偏航的变换（绕 z 轴）
geometry_msgs::msg::TransformStamped transform(double x, double y, double yaw, double z = 0.0)
{
  geometry_msgs::msg::TransformStamped result;
  result.transform.translation.x = x;
  result.transform.translation.y = y;
  result.transform.translation.z = z;
  result.transform.rotation.z = std::sin(yaw / 2.0);
  result.transform.rotation.w = std::cos(yaw / 2.0);
  return result;
}

// 参考系下的“目标点”应被搬到 world 系；参考系下的“速度”只应被旋转、不应被平移。
// 同时验证逆变换能把 world 系的机器人位置换回参考系。
TEST(ReferenceFrameUtils, ReprojectsPositionAndRotatesVelocityWithoutTranslation)
{
  const Eigen::Vector3d target_map(2.0, 0.0, 0.5);
  const Eigen::Vector3d velocity_map(1.0, 0.0, 0.0);
  const auto first = scan_planner::referenceToWorld(transform(1.0, 0.0, 0.0));
  const auto second = scan_planner::referenceToWorld(transform(0.0, 1.0, M_PI / 2.0));

  EXPECT_NEAR((first * target_map).x(), 3.0, 1e-9);
  EXPECT_NEAR((second * target_map).x(), 0.0, 1e-9);
  EXPECT_NEAR((second * target_map).y(), 3.0, 1e-9);
  const Eigen::Vector3d velocity_world = second.linear() * velocity_map;
  EXPECT_NEAR(velocity_world.x(), 0.0, 1e-9);
  EXPECT_NEAR(velocity_world.y(), 1.0, 1e-9);
  EXPECT_NEAR(velocity_world.z(), 0.0, 1e-9);

  const Eigen::Vector3d robot_world(0.0, 2.0, 0.5);
  const Eigen::Vector3d robot_map = second.inverse() * robot_world;
  EXPECT_NEAR(robot_map.x(), 1.0, 1e-9);
  EXPECT_NEAR(robot_map.y(), 0.0, 1e-9);
}

// global_data_ 已是 world 快照时必须原样返回；只有 reference 系轨迹才乘变换。
//   这是 mode3 目标降级后“二次变换”回归的纯函数守卫。
TEST(ReferenceFrameUtils, AlreadyWorldPointIsNotTransformedTwice)
{
  const auto ref_to_world = scan_planner::referenceToWorld(transform(1.0, 2.0, 0.0));
  const Eigen::Vector3d point(3.0, 4.0, 0.5);
  const Eigen::Vector3d from_reference =
      scan_planner::referencePointToWorld(ref_to_world, point, false);
  const Eigen::Vector3d already_world =
      scan_planner::referencePointToWorld(ref_to_world, point, true);

  EXPECT_NEAR(from_reference.x(), 4.0, 1e-9);
  EXPECT_NEAR(from_reference.y(), 6.0, 1e-9);
  EXPECT_NEAR((already_world - point).norm(), 0.0, 1e-12);
}

// 跳变检测：水平/垂直/偏航三个阈值分开。
//   水平 0.29/0.31（阈值 0.3）、垂直 0.49/0.51（阈值 0.5）、偏航 4/6 度（阈值 5 度）。
//   另外验证“水平 0.2 + 垂直 0.45”虽然三维距离 0.49，但两个分量都未超阈值 → 不算跳变。
TEST(ReferenceFrameUtils, DetectsSeparateHorizontalVerticalAndYawChanges)
{
  const auto base = scan_planner::referenceToWorld(transform(0.0, 0.0, 0.0));
  const Eigen::Vector3d robot_world(1.0, 0.0, 0.0);
  const double yaw5 = 5.0 * M_PI / 180.0;

  EXPECT_FALSE(scan_planner::referenceTransformJumped(
      base, scan_planner::referenceToWorld(transform(0.29, 0.0, 0.0)),
      robot_world, 0.3, 0.5, yaw5));
  EXPECT_TRUE(scan_planner::referenceTransformJumped(
      base, scan_planner::referenceToWorld(transform(0.31, 0.0, 0.0)),
      robot_world, 0.3, 0.5, yaw5));

  EXPECT_FALSE(scan_planner::referenceTransformJumped(
      base, scan_planner::referenceToWorld(transform(0.0, 0.0, 0.0, 0.49)),
      robot_world, 0.3, 0.5, yaw5));
  EXPECT_TRUE(scan_planner::referenceTransformJumped(
      base, scan_planner::referenceToWorld(transform(0.0, 0.0, 0.0, 0.51)),
      robot_world, 0.3, 0.5, yaw5));

  EXPECT_FALSE(scan_planner::referenceTransformJumped(
      base, scan_planner::referenceToWorld(transform(0.2, 0.0, 0.0, 0.45)),
      robot_world, 0.3, 0.5, yaw5));

  EXPECT_FALSE(scan_planner::referenceTransformJumped(
      base, scan_planner::referenceToWorld(transform(0.0, 0.0, 4.0 * M_PI / 180.0)),
      Eigen::Vector3d::Zero(), 0.3, 0.5, yaw5));
  EXPECT_TRUE(scan_planner::referenceTransformJumped(
      base, scan_planner::referenceToWorld(transform(0.0, 0.0, 6.0 * M_PI / 180.0)),
      Eigen::Vector3d::Zero(), 0.3, 0.5, yaw5));
}

// 新鲜度与宽限：0.3 秒内算新鲜；超时或时间戳在“未来”太多都算不可用；
// 缺失时长达到宽限值（含等于）即判定超时。
TEST(ReferenceFrameUtils, FreshnessAndGracePolicy)
{
  EXPECT_TRUE(scan_planner::referenceTransformFresh(0.1, 0.3));
  EXPECT_FALSE(scan_planner::referenceTransformFresh(0.31, 0.3));
  EXPECT_FALSE(scan_planner::referenceTransformFresh(-0.1, 0.3));
  EXPECT_FALSE(scan_planner::referenceTfGraceExpired(0.49, 0.5));
  EXPECT_TRUE(scan_planner::referenceTfGraceExpired(0.5, 0.5));
  // 拿到一次新鲜变换会把“缺失起始时刻”清零，
  // 于是下一次丢失是重新计时的全新宽限期，而不是接着上一次累计。
  EXPECT_FALSE(scan_planner::referenceTfGraceExpired(0.0, 0.5));
}
}  // namespace
