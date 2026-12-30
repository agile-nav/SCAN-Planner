// ============================================================================
// 文件：test/test_random_side_utils.cpp
//
// 【测什么】
//   include/plan_manage/random_side_utils.h 的随机侧向安全选边纯函数：
//   - 沿侧向量到第一个不可通行点的可用宽度；
//   - 两侧宽度与 required 的比较结果（both/plus/minus/clamped）；
//   - 用原始随机系数 u 施加侧向选择后的符号与限幅。
//
// 【为什么重要】
//   当前通道场景是“右侧车辆近、左侧空间大”。random 如果仍然左右对称随机，
//   随机中点约有一半概率偏向车辆侧。这里把“按膨胀地图选侧”的几何规则锁住，
//   避免以后回归。
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Core>
#include <plan_manage/random_side_utils.h>

using Eigen::Vector3d;
using scan_planner::RandomSideChoice;
using scan_planner::applyRandomSideChoice;
using scan_planner::decideRandomSide;
using scan_planner::measureLateralFreeWidth;

namespace
{
// 沿 +x 每前进一步都视为可通行；到达 blocked_at 后不可通行。
auto safeUntil(double blocked_at)
{
  return [blocked_at](const Vector3d &p) { return p.x() < blocked_at; };
}
} // namespace

TEST(RandomSideWidth, StopsBeforeFirstBlockedSample)
{
  const double width = measureLateralFreeWidth(
      Vector3d::Zero(), Vector3d::UnitX(), 0.8, 0.05, safeUntil(0.30));
  // 0.05..0.25 可走，0.30 不可走 -> 可用宽度 0.25。
  EXPECT_NEAR(width, 0.25, 1e-9);
}

TEST(RandomSideWidth, ReachesLimitWhenAllSamplesAreFree)
{
  const double width = measureLateralFreeWidth(
      Vector3d::Zero(), Vector3d::UnitX(), 0.80, 0.05,
      [](const Vector3d &) { return true; });
  EXPECT_NEAR(width, 0.80, 1e-9);
}

TEST(RandomSideWidth, CenterBlockedOrInvalidLimitReturnsZero)
{
  EXPECT_DOUBLE_EQ(measureLateralFreeWidth(
                       Vector3d::Zero(), Vector3d::UnitX(), 0.8, 0.05,
                       [](const Vector3d &) { return false; }),
                   0.0);
  EXPECT_DOUBLE_EQ(measureLateralFreeWidth(
                       Vector3d::Zero(), Vector3d::UnitX(), 0.0, 0.05,
                       [](const Vector3d &) { return true; }),
                   0.0);
  EXPECT_DOUBLE_EQ(measureLateralFreeWidth(
                       Vector3d::Zero(), Vector3d::UnitX(), -0.1, 0.05,
                       [](const Vector3d &) { return true; }),
                   0.0);
  EXPECT_DOUBLE_EQ(measureLateralFreeWidth(
                       Vector3d::Zero(), Vector3d::UnitX(), 0.8, 0.0,
                       [](const Vector3d &) { return true; }),
                   0.0);
}

TEST(RandomSideDecision, BothSidesEnoughKeepsSymmetricRandom)
{
  const auto d = decideRandomSide(0.90, 0.85, 0.80, 0.20, 1.20);
  EXPECT_EQ(d.choice, RandomSideChoice::kBoth);
  EXPECT_DOUBLE_EQ(d.max_abs_u, 0.5);
  EXPECT_FALSE(d.clamped);
}

TEST(RandomSideDecision, OneSideEnoughForcesThatSide)
{
  const auto plus = decideRandomSide(0.80, 0.15, 0.80, 0.20, 1.20);
  EXPECT_EQ(plus.choice, RandomSideChoice::kPlus);
  EXPECT_DOUBLE_EQ(plus.max_abs_u, 0.5);
  EXPECT_FALSE(plus.clamped);

  const auto minus = decideRandomSide(0.15, 0.80, 0.80, 0.20, 1.20);
  EXPECT_EQ(minus.choice, RandomSideChoice::kMinus);
  EXPECT_DOUBLE_EQ(minus.max_abs_u, 0.5);
  EXPECT_FALSE(minus.clamped);
}

TEST(RandomSideDecision, NeitherSideEnoughPicksWiderAndClampsMagnitude)
{
  // width=0.5, margin=0.2 -> 允许最大偏移 0.3；base=1.2 -> |u|<=0.25。
  const auto d = decideRandomSide(0.50, 0.20, 0.80, 0.20, 1.20);
  EXPECT_EQ(d.choice, RandomSideChoice::kPlus);
  EXPECT_DOUBLE_EQ(d.max_abs_u, 0.25);
  EXPECT_TRUE(d.clamped);
}

TEST(RandomSideDecision, MarginBeyondWidthClampsToZero)
{
  const auto d = decideRandomSide(0.10, 0.05, 0.80, 0.20, 1.20);
  EXPECT_EQ(d.choice, RandomSideChoice::kPlus);
  EXPECT_DOUBLE_EQ(d.max_abs_u, 0.0);
  EXPECT_TRUE(d.clamped);
}

TEST(RandomSideDecision, MaxAbsUIsNeverAboveHalf)
{
  // 即使 (width-margin)/base 很大，也不能突破 u 的原始上限 0.5。
  const auto d = decideRandomSide(0.70, 0.60, 1.00, 0.20, 0.40);
  EXPECT_TRUE(d.clamped);
  EXPECT_DOUBLE_EQ(d.max_abs_u, 0.5);
}

TEST(RandomSideApply, FixedSideKeepsMagnitudeAndSetsSign)
{
  scan_planner::RandomSideDecision plus;
  plus.choice = RandomSideChoice::kPlus;
  plus.max_abs_u = 0.5;
  EXPECT_NEAR(applyRandomSideChoice(-0.40, plus), 0.40, 1e-12);
  EXPECT_NEAR(applyRandomSideChoice(0.40, plus), 0.40, 1e-12);

  scan_planner::RandomSideDecision minus;
  minus.choice = RandomSideChoice::kMinus;
  minus.max_abs_u = 0.5;
  EXPECT_NEAR(applyRandomSideChoice(-0.40, minus), -0.40, 1e-12);
  EXPECT_NEAR(applyRandomSideChoice(0.40, minus), -0.40, 1e-12);
}

TEST(RandomSideApply, BothSidesKeepsOriginalSignedRandom)
{
  scan_planner::RandomSideDecision both;
  both.choice = RandomSideChoice::kBoth;
  both.max_abs_u = 0.5;
  EXPECT_DOUBLE_EQ(applyRandomSideChoice(-0.37, both), -0.37);
  EXPECT_DOUBLE_EQ(applyRandomSideChoice(0.37, both), 0.37);
}

TEST(RandomSideApply, ClampedSideRespectsMaxAbsU)
{
  scan_planner::RandomSideDecision plus;
  plus.choice = RandomSideChoice::kPlus;
  plus.max_abs_u = 0.25;
  EXPECT_NEAR(applyRandomSideChoice(-0.40, plus), 0.25, 1e-12);
  EXPECT_NEAR(applyRandomSideChoice(0.10, plus), 0.10, 1e-12);

  scan_planner::RandomSideDecision minus;
  minus.choice = RandomSideChoice::kMinus;
  minus.max_abs_u = 0.25;
  EXPECT_NEAR(applyRandomSideChoice(-0.40, minus), -0.25, 1e-12);
}

TEST(RandomSideScene, VehicleSideIsExcludedWhenClearanceIsSmall)
{
  // 当前场景近似值：右侧膨胀后剩余约 0.15 m，左侧约 2.95 m。
  // n=1、dist=3 m、margin=0.2 m 时 required 约 0.80 m。
  const double scale = 0.989 - 0.978 / (1 + 0.989);
  const double base = 0.8 * 3.0 * scale;
  const double required = 0.5 * base + 0.2;
  const auto decision = decideRandomSide(2.95, 0.15, required, 0.2, base);
  EXPECT_EQ(decision.choice, RandomSideChoice::kPlus);
  EXPECT_FALSE(decision.clamped);
  // 原始随机数为负（原本会偏到 -L = 车辆侧）时，也应被翻到 +L。
  EXPECT_GT(applyRandomSideChoice(-0.35, decision), 0.0);
  EXPECT_NEAR(applyRandomSideChoice(-0.35, decision), 0.35, 1e-12);
}
