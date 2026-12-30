#ifndef PLAN_MANAGE_RANDOM_SIDE_UTILS_H
#define PLAN_MANAGE_RANDOM_SIDE_UTILS_H

// ============================================================================
// 文件：include/plan_manage/random_side_utils.h
//
// 【这个文件是干什么的】
//   random 初始路径的“侧向安全选边”纯函数。
//
//   背景：原来 random 中点沿着起点->目标连线的垂直方向左右等概率随机：
//     M = (S + T) / 2 + u * dist * 0.8 * scale * L,  u in [-0.5, 0.5]
//   如果某一侧是车辆/墙等障碍，随机点可能被抽到那一侧。这里先从基准中点
//   沿 +L 和 -L 量出两侧到膨胀障碍的可用宽度，再决定这次 random 允许哪些侧：
//     - 两侧都足够宽：保持原来的左右随机；
//     - 只有一侧足够宽：强制选这一侧（随机幅度仍随机）；
//     - 两侧都不够：选较宽的一侧，并压缩随机幅度，避免把中点送到障碍侧。
//
//   这里的宽度是到“膨胀障碍外边界”的距离；机器人半径/双圆柱已经包含在
//   地图膨胀层里，不需要再在 margin 里重复扣一次。
// ============================================================================

#include <algorithm>
#include <cmath>
#include <limits>

#include <Eigen/Core>

namespace scan_planner
{
  // 随机系数 u 的绝对值上限：原公式 u = rand()/RAND_MAX - 0.5。
  inline constexpr double kRandomSideMaxAbsU = 0.5;

  // 侧向选择结果：
  //   kBoth  = 左右都允许（保持原来的对称随机）
  //   kPlus  = 只允许 +L 方向
  //   kMinus = 只允许 -L 方向
  enum class RandomSideChoice
  {
    kBoth = 0,
    kPlus = 1,
    kMinus = 2,
  };

  inline const char *randomSideChoiceName(RandomSideChoice choice)
  {
    switch (choice)
    {
    case RandomSideChoice::kBoth:
      return "both";
    case RandomSideChoice::kPlus:
      return "plus";
    case RandomSideChoice::kMinus:
      return "minus";
    }
    return "unknown";
  }

  struct RandomSideDecision
  {
    // 允许的侧向。kBoth 时保持原 u 的符号随机；kPlus/kMinus 时固定符号。
    RandomSideChoice choice{RandomSideChoice::kBoth};
    // 允许的最大 |u|；正常为 0.5。只有两侧都放不下时才可能被压小。
    double max_abs_u{kRandomSideMaxAbsU};
    // true 表示“两侧都不满足 required，选了较宽侧并限幅”。
    bool clamped{false};
  };

  // 从 center 沿 direction 逐 step 向外探测，返回第一个不满足 safe 的点之前
  // 的可用宽度（最多 limit）。safe 返回 true 表示该点可通行。
  //
  // 约定：
  //   - direction 必须是单位向量；
  //   - center 本身若不 safe，返回 0；
  //   - limit <= 0 或 step <= 0 时返回 0。
  // 这样调用方可以传“膨胀地图可用性”的 lambda，而纯函数本身不依赖 ROS/GridMap。
  template <typename SafeFn>
  inline double measureLateralFreeWidth(const Eigen::Vector3d &center,
                                        const Eigen::Vector3d &direction,
                                        double limit, double step,
                                        const SafeFn &safe)
  {
    if (!(limit > 0.0) || !(step > 0.0) || !std::isfinite(limit) ||
        !std::isfinite(step))
      return 0.0;
    if (!safe(center))
      return 0.0;

    double width = 0.0;
    for (double d = step; d <= limit + 1e-9; d += step)
    {
      if (!safe(center + direction * d))
        break;
      width = d;
    }
    return std::min(width, limit);
  }

  // 根据两侧可用宽度决定随机侧与幅度上限。
  //
  //   required = max_offset + margin
  //   两侧都 >= required  -> kBoth，保持左右对称随机
  //   仅一侧 >= required  -> 强制该侧
  //   两侧都不足         -> 选较宽侧，max_abs_u 按 (width - margin) / base 限幅
  //
  // base_offset_per_u = 0.8 * dist * scale，即原公式里 u=1 时的偏移量。
  inline RandomSideDecision decideRandomSide(double width_plus, double width_minus,
                                             double required, double margin,
                                             double base_offset_per_u)
  {
    RandomSideDecision out;

    const double wp = std::isfinite(width_plus) ? std::max(0.0, width_plus) : 0.0;
    const double wm = std::isfinite(width_minus) ? std::max(0.0, width_minus) : 0.0;
    const double req = std::isfinite(required) ? std::max(0.0, required) : 0.0;
    const double safe_margin = std::isfinite(margin) ? std::max(0.0, margin) : 0.0;
    constexpr double kEps = 1e-9;

    const bool plus_ok = wp + kEps >= req;
    const bool minus_ok = wm + kEps >= req;

    if (plus_ok && minus_ok)
    {
      out.choice = RandomSideChoice::kBoth;
      out.max_abs_u = kRandomSideMaxAbsU;
      out.clamped = false;
      return out;
    }
    if (plus_ok)
    {
      out.choice = RandomSideChoice::kPlus;
      out.max_abs_u = kRandomSideMaxAbsU;
      out.clamped = false;
      return out;
    }
    if (minus_ok)
    {
      out.choice = RandomSideChoice::kMinus;
      out.max_abs_u = kRandomSideMaxAbsU;
      out.clamped = false;
      return out;
    }

    // 两侧都不满足 required：选较宽的一侧，并把偏移限制在该侧余量内。
    const bool use_plus = wp >= wm;
    out.choice = use_plus ? RandomSideChoice::kPlus : RandomSideChoice::kMinus;
    out.clamped = true;
    const double width = use_plus ? wp : wm;
    if (std::isfinite(base_offset_per_u) && base_offset_per_u > 1e-9)
    {
      const double allowed_offset = std::max(0.0, width - safe_margin);
      out.max_abs_u = std::clamp(allowed_offset / base_offset_per_u,
                                 0.0, kRandomSideMaxAbsU);
    }
    else
    {
      out.max_abs_u = kRandomSideMaxAbsU;
    }
    return out;
  }

  // 把原始随机系数 u_raw 施加到侧向决策上：
  //   kBoth  -> 保留原符号与大小（左右对称随机）
  //   kPlus  -> 取绝对值，符号固定为正
  //   kMinus -> 取绝对值，符号固定为负
  // 一定不超过 decision.max_abs_u。
  inline double applyRandomSideChoice(double raw_u, const RandomSideDecision &decision)
  {
    if (decision.choice == RandomSideChoice::kBoth)
      return raw_u;

    const double max_abs = std::max(0.0, decision.max_abs_u);
    const double magnitude = std::min(std::fabs(raw_u), max_abs);
    return decision.choice == RandomSideChoice::kPlus ? magnitude : -magnitude;
  }

} // namespace scan_planner

#endif // PLAN_MANAGE_RANDOM_SIDE_UTILS_H
