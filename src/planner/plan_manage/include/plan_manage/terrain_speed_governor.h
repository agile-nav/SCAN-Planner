// ============================================================================
// 文件：include/plan_manage/terrain_speed_governor.h
//
// 【这个文件是干什么的】
//   “地形速度调节器”：根据前方参考路径的坡度/高差，决定当前应该用
//   “平地速度”还是“楼梯速度”。
//
// 【为什么放在这里】
//   它是纯计算（只依赖 Eigen 和 STL），不依赖 ROS、地图和 FSM，
//   因此可以直接用 gtest 覆盖：
//     · 平地 → 不切换
//     · 坡道 → 进入 STAIR
//     · 台阶（相邻点高差）→ 进入 STAIR
//     · 滞回：短暂平地不会立刻退出
//     · 限速变化率（slew）
//
// 【它不做什么】
//   - 不做真正的台阶语义识别（这是后续 TerrainAnalyzer 的事）；
//   - 不直接改规划器/控制器，只输出一个 SpeedLimit 结构；
//   - 不负责“提前多远看到楼梯”（由调用方按 lookahead 采样路径）。
// ============================================================================
#ifndef PLAN_MANAGE_TERRAIN_SPEED_GOVERNOR_H
#define PLAN_MANAGE_TERRAIN_SPEED_GOVERNOR_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <Eigen/Core>

namespace scan_planner
{

// ---------------------------------------------------------------------------
// 配置
//
// speed_flat / acc_flat 允许 <=0：表示“用规划器当前的基准值”（由 FSM 填）。
// 其余阈值都按“绝对值”使用，因此上坡与下坡共用同一套判定。
// ---------------------------------------------------------------------------
struct TerrainSpeedConfig
{
  bool enable{true};

  // 平地/楼梯两档速度、加速度
  double speed_flat{0.0};   // m/s，<=0 表示使用规划器基准 max_vel
  double speed_stair{0.30}; // m/s
  double acc_flat{0.0};     // m/s^2，<=0 表示使用规划器基准 max_acc
  double acc_stair{0.60};   // m/s^2

  // 坡度阈值（|dz| / ds）
  double stair_enter_slope{0.10};
  double stair_exit_slope{0.05};

  // 相邻采样点的高差阈值（米）；只对水平距离 <= step_ds_max 的点对生效
  double stair_enter_step{0.10};
  double stair_exit_step{0.05};

  // 进入/退出楼梯的去抖时间（秒）
  double confirm_time{0.30};
  double exit_time{1.00};

  // 限速变化率（m/s^2）；<=0 表示不限制
  double slew{0.50};
  // 单次 update 最多按多少秒的 dt 计算 slew。
  //   规划/优化偶尔会阻塞 0.5~1.2s；若直接用真实 dt，恢复后的第一拍
  //   会一次降/升 0.4~0.8 m/s，看起来像阶跃。默认按一个检测周期封顶，
  //   保证实际 slew 不超过配置的 m/s²。
  double max_slew_dt{0.10};

  // 计算 max_step 时允许的最大水平间距（米）。
  // 太大时会把“长距离爬升”误当成单步高差；0.30m 约等于一个踏面宽度。
  double step_ds_max{0.30};
};

struct PathTerrainFeature
{
  bool valid{false};
  double median_slope{0.0};
  double p90_slope{0.0};
  // 窗口内最陡的一段。短楼梯/短坡会被 p90 稀释，max_slope 用来提前发现。
  double max_slope{0.0};
  double max_step{0.0};
  bool stair_enter_like{false};
  bool stair_exit_like{false};
  std::size_t sample_count{0};
};

struct SpeedLimit
{
  double v_max{0.0};
  double a_max{0.0};
  bool stair{false};
  const char *source{"flat_path"};
};

// 线性插值分位数（q ∈ [0,1]）；调用方保证 values 非空。
inline double terrainPercentile(std::vector<double> values, double q)
{
  if (values.empty())
    return 0.0;
  std::sort(values.begin(), values.end());
  const double pos = std::clamp(q, 0.0, 1.0) * static_cast<double>(values.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
  const std::size_t hi = std::min(lo + 1, values.size() - 1);
  const double t = pos - static_cast<double>(lo);
  return values[lo] * (1.0 - t) + values[hi] * t;
}

// 对“从机器人当前位置向前”的一段世界系路径做几何分析。
//   points[0] 应是机器人当前位置（或路径上最近点），后续点按前进方向排列。
inline PathTerrainFeature analyzePathTerrain(const std::vector<Eigen::Vector3d> &points,
                                             const TerrainSpeedConfig &cfg)
{
  PathTerrainFeature feature;
  if (points.size() < 2)
    return feature;

  std::vector<double> slopes;
  slopes.reserve(points.size() - 1);

  for (std::size_t i = 1; i < points.size(); ++i)
  {
    const double dx = points[i].x() - points[i - 1].x();
    const double dy = points[i].y() - points[i - 1].y();
    const double ds = std::hypot(dx, dy);
    if (ds < 1e-4)
      continue;

    const double dz = points[i].z() - points[i - 1].z();
    slopes.push_back(std::fabs(dz) / ds);

    if (ds <= std::max(1e-3, cfg.step_ds_max))
      feature.max_step = std::max(feature.max_step, std::fabs(dz));
  }

  if (slopes.empty())
    return feature;

  feature.valid = true;
  feature.sample_count = slopes.size();
  feature.median_slope = terrainPercentile(slopes, 0.50);
  feature.p90_slope = terrainPercentile(slopes, 0.90);
  feature.max_slope = *std::max_element(slopes.begin(), slopes.end());

  // 进入条件：p90 看“整段是否坡道”，max_slope 看“窗口内是否有短陡段”，
  //   max_step 看“是否有台阶”。三者任一成立都进入，避免短楼梯被 p90 稀释。
  feature.stair_enter_like =
      feature.p90_slope >= cfg.stair_enter_slope ||
      feature.max_slope >= 2.0 * cfg.stair_enter_slope ||
      feature.max_step >= cfg.stair_enter_step;
  // 退出条件必须三者同时满足，避免短陡段/台阶还在窗口里就提前恢复。
  feature.stair_exit_like =
      feature.p90_slope <= cfg.stair_exit_slope &&
      feature.max_slope <= cfg.stair_exit_slope &&
      feature.max_step <= cfg.stair_exit_step;
  return feature;
}

// ---------------------------------------------------------------------------
// 带滞回的状态机
//
//   FLAT --(连续 confirm_time 满足 enter 条件)--> STAIR
//   STAIR --(连续 exit_time 满足 exit 条件)-----> FLAT
//
// 输出速度/加速度再做 slew 限幅，避免阶跃。
// ---------------------------------------------------------------------------
class TerrainSpeedGovernor
{
public:
  void configure(const TerrainSpeedConfig &cfg)
  {
    cfg_ = cfg;
    reset();
  }

  // 运行中只更新速度/加速度等配置，保留 FLAT/STAIR 状态和当前 applied_v_。
  //   reset() 会把 applied_v_ 拉回新的 speed_flat；在楼梯上改限值时会造成
  //   “低速 -> 平地速度”的阶跃，因此参数热更新走这里。
  void reconfigure(const TerrainSpeedConfig &cfg)
  {
    cfg_ = cfg;
    const double lo = 0.0;
    applied_v_ = std::clamp(applied_v_, lo, cfg_.speed_flat);
    applied_a_ = std::clamp(applied_a_, lo, cfg_.acc_flat);
  }

  void reset()
  {
    initialized_ = false;
    stair_ = false;
    stair_since_ = -1.0;
    flat_since_ = -1.0;
    last_update_ = -1.0;
    applied_v_ = cfg_.speed_flat;
    applied_a_ = cfg_.acc_flat;
    feature_ = PathTerrainFeature{};
  }

  // path 为空/无效时保持当前输出，不主动切换状态。
  SpeedLimit update(const std::vector<Eigen::Vector3d> &path, double now_sec)
  {
    const PathTerrainFeature feature = analyzePathTerrain(path, cfg_);
    feature_ = feature;

    const double dt =
        (last_update_ >= 0.0 && now_sec > last_update_) ? (now_sec - last_update_) : 0.0;
    // 用实际 dt 但封顶：长时间阻塞后不要一次性把限速拉到底。
    const double slew_dt = std::min(dt, std::max(0.0, cfg_.max_slew_dt));
    last_update_ = now_sec;

    if (feature.valid)
    {
      if (!stair_)
      {
        if (feature.stair_enter_like)
        {
          if (stair_since_ < 0.0)
            stair_since_ = now_sec;
          if (now_sec - stair_since_ >= std::max(0.0, cfg_.confirm_time))
          {
            stair_ = true;
            flat_since_ = -1.0;
          }
        }
        else
        {
          stair_since_ = -1.0;
        }
      }
      else
      {
        if (feature.stair_exit_like)
        {
          if (flat_since_ < 0.0)
            flat_since_ = now_sec;
          if (now_sec - flat_since_ >= std::max(0.0, cfg_.exit_time))
          {
            stair_ = false;
            stair_since_ = -1.0;
          }
        }
        else
        {
          flat_since_ = -1.0;
        }
      }
    }

    const double target_v = stair_ ? cfg_.speed_stair : cfg_.speed_flat;
    const double target_a = stair_ ? cfg_.acc_stair : cfg_.acc_flat;

    if (!initialized_)
    {
      applied_v_ = target_v;
      applied_a_ = target_a;
      initialized_ = true;
    }
    else
    {
      if (cfg_.slew > 0.0 && slew_dt > 0.0)
      {
        const double max_delta = cfg_.slew * slew_dt;
        applied_v_ += std::clamp(target_v - applied_v_, -max_delta, max_delta);
        // 加速度不做 slew：它只在重规划时生效，不直接下发。
        applied_a_ = target_a;
      }
      else
      {
        applied_v_ = target_v;
        applied_a_ = target_a;
      }
    }

    SpeedLimit limit;
    limit.v_max = applied_v_;
    limit.a_max = applied_a_;
    limit.stair = stair_;
    limit.source = stair_ ? "stair_path" : "flat_path";
    return limit;
  }

  bool stair() const { return stair_; }
  double currentSpeed() const { return applied_v_; }
  double currentAcc() const { return applied_a_; }
  const PathTerrainFeature &feature() const { return feature_; }
  const TerrainSpeedConfig &config() const { return cfg_; }

private:
  TerrainSpeedConfig cfg_;
  bool initialized_{false};
  bool stair_{false};
  double stair_since_{-1.0};
  double flat_since_{-1.0};
  double last_update_{-1.0};
  double applied_v_{0.0};
  double applied_a_{0.0};
  PathTerrainFeature feature_;
};

} // namespace scan_planner

#endif // PLAN_MANAGE_TERRAIN_SPEED_GOVERNOR_H
