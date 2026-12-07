#include <gtest/gtest.h>

#include <plan_manage/terrain_speed_governor.h>
#include <plan_manage/terrain_speed_mode.h>

using namespace scan_planner;

TEST(TerrainSpeedMode, NamesAndParsing)
{
  EXPECT_STREQ(terrainSpeedModeName(TerrainSpeedMode::AUTO), "AUTO");
  EXPECT_STREQ(terrainSpeedModeName(TerrainSpeedMode::OFF), "OFF");
  EXPECT_STREQ(terrainSpeedModeName(TerrainSpeedMode::FORCE_FLAT), "FORCE_FLAT");
  EXPECT_STREQ(terrainSpeedModeName(TerrainSpeedMode::FORCE_STAIR), "FORCE_STAIR");

  TerrainSpeedMode mode = TerrainSpeedMode::OFF;
  EXPECT_TRUE(parseTerrainSpeedMode(0, mode));
  EXPECT_EQ(mode, TerrainSpeedMode::AUTO);
  EXPECT_TRUE(parseTerrainSpeedMode(3, mode));
  EXPECT_EQ(mode, TerrainSpeedMode::FORCE_STAIR);
  EXPECT_FALSE(parseTerrainSpeedMode(-1, mode));
  EXPECT_FALSE(parseTerrainSpeedMode(4, mode));
}

TEST(TerrainSpeedMode, LegacyEnableMapping)
{
  EXPECT_EQ(terrainModeFromLegacyEnable(true), TerrainSpeedMode::AUTO);
  EXPECT_EQ(terrainModeFromLegacyEnable(false), TerrainSpeedMode::OFF);
}

TEST(TerrainSpeedGovernor, ReconfigurePreservesAppliedSpeed)
{
  TerrainSpeedConfig cfg;
  cfg.speed_flat = 1.0;
  cfg.speed_stair = 0.5;
  cfg.acc_flat = 1.5;
  cfg.acc_stair = 1.0;
  cfg.slew = 0.0;
  cfg.confirm_time = 0.0;
  cfg.exit_time = 0.0;

  TerrainSpeedGovernor governor;
  governor.configure(cfg);

  // 一段明显上坡，进入 STAIR 并输出 0.5
  std::vector<Eigen::Vector3d> path{
      Eigen::Vector3d(0.0, 0.0, 0.0),
      Eigen::Vector3d(0.5, 0.0, 0.5),
      Eigen::Vector3d(1.0, 0.0, 1.0)};
  const SpeedLimit limit = governor.update(path, 10.0);
  ASSERT_TRUE(governor.stair());
  EXPECT_NEAR(limit.v_max, 0.5, 1e-9);

  // 只改限值、不复位状态：仍应保持 STAIR，且 speed_stair 变为 0.4
  cfg.speed_stair = 0.4;
  cfg.acc_stair = 0.8;
  governor.reconfigure(cfg);
  EXPECT_TRUE(governor.stair());
  EXPECT_NEAR(governor.currentSpeed(), 0.5, 1e-9);  // 下一拍由 slew 逼近 0.4
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
