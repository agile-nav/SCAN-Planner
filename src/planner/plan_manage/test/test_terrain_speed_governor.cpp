// ============================================================================
// 文件：test/test_terrain_speed_governor.cpp
//
// 【测什么】
//   include/plan_manage/terrain_speed_governor.h 的纯几何/状态机：
//     · 平地路径不切楼梯
//     · 坡道路径在 confirm_time 后切楼梯
//     · 台阶（相邻点高差）能切楼梯
//     · 短暂平地不会立刻退出（exit_time 滞回）
//     · slew 限制速度变化率
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "plan_manage/terrain_speed_governor.h"

namespace
{
using scan_planner::PathTerrainFeature;
using scan_planner::TerrainSpeedConfig;
using scan_planner::TerrainSpeedGovernor;
using scan_planner::analyzePathTerrain;

std::vector<Eigen::Vector3d> makePath(double slope, double step_at_x = -1.0,
                                      double step_height = 0.0)
{
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i <= 40; ++i)
  {
    const double x = 0.05 * i;
    double z = slope * x;
    if (step_at_x >= 0.0 && x >= step_at_x)
      z += step_height;
    points.emplace_back(x, 0.0, z);
  }
  return points;
}

TerrainSpeedConfig makeConfig()
{
  TerrainSpeedConfig cfg;
  cfg.enable = true;
  cfg.speed_flat = 0.70;
  cfg.speed_stair = 0.30;
  cfg.acc_flat = 1.00;
  cfg.acc_stair = 0.50;
  cfg.stair_enter_slope = 0.10;
  cfg.stair_exit_slope = 0.05;
  cfg.stair_enter_step = 0.10;
  cfg.stair_exit_step = 0.05;
  cfg.confirm_time = 0.30;
  cfg.exit_time = 1.00;
  cfg.slew = 100.0;  // 测试默认让它立即生效；单独的 slew 用例会覆盖
  cfg.step_ds_max = 0.30;
  cfg.max_slew_dt = 10.0;  // 单测里允许用大 dt 验证 slew 本身
  return cfg;
}
}  // namespace

TEST(TerrainPathAnalysis, FlatPathIsNotStair)
{
  const auto cfg = makeConfig();
  const auto feature = analyzePathTerrain(makePath(0.0), cfg);
  EXPECT_TRUE(feature.valid);
  EXPECT_FALSE(feature.stair_enter_like);
  EXPECT_TRUE(feature.stair_exit_like);
  EXPECT_NEAR(feature.p90_slope, 0.0, 1e-9);
}

TEST(TerrainPathAnalysis, RampIsStairLike)
{
  const auto cfg = makeConfig();
  const auto feature = analyzePathTerrain(makePath(0.20), cfg);
  EXPECT_TRUE(feature.valid);
  EXPECT_TRUE(feature.stair_enter_like);
  EXPECT_FALSE(feature.stair_exit_like);
  EXPECT_NEAR(feature.p90_slope, 0.20, 1e-6);
}

TEST(TerrainPathAnalysis, DownRampIsAlsoStairLike)
{
  const auto cfg = makeConfig();
  const auto feature = analyzePathTerrain(makePath(-0.20), cfg);
  EXPECT_TRUE(feature.valid);
  EXPECT_TRUE(feature.stair_enter_like);
  EXPECT_NEAR(feature.p90_slope, 0.20, 1e-6);
}

TEST(TerrainPathAnalysis, ShortSteepSegmentIsNotDilutedByP90)
{
  // 长平地中只有最后一小段陡坡：p90 可能被稀释，但 max_slope 必须能抓到。
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i <= 40; ++i)
  {
    const double x = 0.05 * i;
    const double z = (x >= 1.8) ? (x - 1.8) * 0.40 : 0.0;
    points.emplace_back(x, 0.0, z);
  }
  const auto feature = analyzePathTerrain(points, makeConfig());
  EXPECT_TRUE(feature.valid);
  EXPECT_TRUE(feature.stair_enter_like);
  EXPECT_GT(feature.max_slope, 0.20);
}

TEST(TerrainPathAnalysis, SingleStepIsStairLike)
{
  const auto cfg = makeConfig();
  const auto feature = analyzePathTerrain(makePath(0.0, 1.0, 0.15), cfg);
  EXPECT_TRUE(feature.valid);
  EXPECT_TRUE(feature.stair_enter_like);
  EXPECT_NEAR(feature.max_step, 0.15, 1e-6);
}

TEST(TerrainSpeedGovernor, EntersStairAfterConfirmTime)
{
  TerrainSpeedGovernor governor;
  governor.configure(makeConfig());

  auto flat = governor.update(makePath(0.0), 0.00);
  EXPECT_FALSE(flat.stair);
  EXPECT_NEAR(flat.v_max, 0.70, 1e-9);

  // 第一次看到坡道：开始计时，但还没到 confirm_time
  auto pending = governor.update(makePath(0.20), 0.10);
  EXPECT_FALSE(pending.stair);

  // 超过 confirm_time 后进入 STAIR
  auto stair = governor.update(makePath(0.20), 0.45);
  EXPECT_TRUE(stair.stair);
  EXPECT_NEAR(stair.v_max, 0.30, 1e-9);
  EXPECT_NEAR(stair.a_max, 0.50, 1e-9);
  EXPECT_STREQ(stair.source, "stair_path");
}

TEST(TerrainSpeedGovernor, FlatDoesNotImmediatelyExitStair)
{
  TerrainSpeedGovernor governor;
  governor.configure(makeConfig());

  governor.update(makePath(0.20), 0.00);
  governor.update(makePath(0.20), 0.40);
  ASSERT_TRUE(governor.stair());

  // 短暂平地：仍在 exit_time 内，保持 STAIR
  auto still_stair = governor.update(makePath(0.0), 0.80);
  EXPECT_TRUE(still_stair.stair);

  // 持续平地超过 exit_time（从 0.8s 起算，需到 1.8s 之后）：回 FLAT
  auto flat = governor.update(makePath(0.0), 1.90);
  EXPECT_FALSE(flat.stair);
  EXPECT_NEAR(flat.v_max, 0.70, 1e-9);
  EXPECT_STREQ(flat.source, "flat_path");
}

TEST(TerrainSpeedGovernor, LongGapIsCappedByMaxSlewDt)
{
  auto cfg = makeConfig();
  cfg.speed_flat = 1.0;
  cfg.speed_stair = 0.5;
  cfg.confirm_time = 0.0;
  cfg.slew = 0.8;
  cfg.max_slew_dt = 0.2;
  TerrainSpeedGovernor governor;
  governor.configure(cfg);

  auto flat = governor.update(makePath(0.0), 0.0);
  EXPECT_NEAR(flat.v_max, 1.0, 1e-9);

  // 规划阻塞 1.0s 后恢复：只按 0.2s 的 slew 计算，不能一次降到 0.5。
  auto changing = governor.update(makePath(0.20), 1.0);
  EXPECT_TRUE(changing.stair);
  EXPECT_NEAR(changing.v_max, 0.84, 1e-6);
}

TEST(TerrainSpeedGovernor, SlewLimitsSpeedChange)
{
  auto cfg = makeConfig();
  cfg.confirm_time = 0.0;
  cfg.slew = 0.20;
  TerrainSpeedGovernor governor;
  governor.configure(cfg);

  auto flat = governor.update(makePath(0.0), 0.0);
  EXPECT_NEAR(flat.v_max, 0.70, 1e-9);

  // 1 秒内目标从 0.70 降到 0.30；slew=0.2 => 只降 0.20，到 0.50
  auto changing = governor.update(makePath(0.20), 1.0);
  EXPECT_TRUE(changing.stair);
  EXPECT_NEAR(changing.v_max, 0.50, 1e-6);
}
