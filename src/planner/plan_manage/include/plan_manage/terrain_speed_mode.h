// ============================================================================
// 文件：include/plan_manage/terrain_speed_mode.h
//
// 地形限速的运行模式。它只定义模式及名称，不依赖 ROS/FSM，便于单测。
//
//   AUTO        自动根据前方路径坡度/台阶在 FLAT/STAIR 之间切换
//   OFF         关闭地形限速，恢复规划器基准 max_vel/max_acc
//   FORCE_FLAT  固定使用配置的平地速度/加速度
//   FORCE_STAIR 固定使用配置的楼梯速度/加速度
// ============================================================================
#ifndef PLAN_MANAGE_TERRAIN_SPEED_MODE_H
#define PLAN_MANAGE_TERRAIN_SPEED_MODE_H

#include <cstdint>
#include <string>

namespace scan_planner
{

enum class TerrainSpeedMode : std::uint8_t
{
  AUTO = 0,
  OFF = 1,
  FORCE_FLAT = 2,
  FORCE_STAIR = 3,
};

inline const char *terrainSpeedModeName(TerrainSpeedMode mode)
{
  switch (mode)
  {
  case TerrainSpeedMode::AUTO:
    return "AUTO";
  case TerrainSpeedMode::OFF:
    return "OFF";
  case TerrainSpeedMode::FORCE_FLAT:
    return "FORCE_FLAT";
  case TerrainSpeedMode::FORCE_STAIR:
    return "FORCE_STAIR";
  }
  return "UNKNOWN";
}

inline bool parseTerrainSpeedMode(int value, TerrainSpeedMode &mode)
{
  if (value < static_cast<int>(TerrainSpeedMode::AUTO) ||
      value > static_cast<int>(TerrainSpeedMode::FORCE_STAIR))
    return false;
  mode = static_cast<TerrainSpeedMode>(value);
  return true;
}

// 旧参数 fsm.terrain_speed_enable 的兼容映射：
//   true  -> AUTO
//   false -> OFF
inline TerrainSpeedMode terrainModeFromLegacyEnable(bool enabled)
{
  return enabled ? TerrainSpeedMode::AUTO : TerrainSpeedMode::OFF;
}

} // namespace scan_planner

#endif // PLAN_MANAGE_TERRAIN_SPEED_MODE_H
