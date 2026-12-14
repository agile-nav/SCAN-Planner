// ============================================================================
// 文件：include/traj_utils/spline_traj.h
//
// 【这个文件是干什么的】
//   插值型三次样条：一条 C² 连续、严格穿过所有输入点的曲线。
//   数学上它就是“自然端点条件下的三次 B 样条”（B 样条的控制点表示与这里的
//   分段三次多项式表示描述的是同一条曲线），但用分段多项式形式存储后：
//     · 求解是一次三对角方程（Thomas）→ O(N)，不再是 min-snap 的 O(N³)；
//     · 求值是二分查段 + 三次求值 → 每次十几纳秒。
//
// 【时间参数化】
//   曲线本身按弦长参数化；再按名义速度把弦长映射成时间：
//     段内 t 线性于弦长，段时长 = 弦长 / 速度；
//   首尾 ramp_length 米内速度从 0.5*nominal_vel 平滑升到 nominal_vel（smoothstep），
//   这样速度在节点处连续（不会出现“分段时间 ×2”导致的 ±0.5 m/s 跳变）。
//   ramp_length=0 时退化为匀速。
//
// 【它不做什么】
//   · 不做避障（外部全局路径已经保证可通行）；
//   · 不做时间最优（速度由名义速度与首尾斜坡决定）。
// ============================================================================
#ifndef TRAJ_UTILS_SPLINE_TRAJ_H_
#define TRAJ_UTILS_SPLINE_TRAJ_H_

#include <cstddef>
#include <vector>

#include <Eigen/Eigen>

namespace scan_planner
{

class SplineTraj
{
public:
  SplineTraj() = default;

  // points         : 三维点列（至少 2 个；内部会去掉距离 < 1e-3 m 的重复点）
  // nominal_vel    : 名义速度 (m/s)，必须 > 0
  // ramp_length    : 首尾速度从 0.5v 平滑升到 v 的距离 (m)；0 = 匀速
  // 返回 false 表示输入退化（点数不足 / 非有限 / 总长 ~0），
  //   此时 empty()==true、getTimeSum()==0，调用方按“非正时长”处理。
  bool build(const std::vector<Eigen::Vector3d> &points, double nominal_vel,
             double ramp_length = 1.0);

  bool empty() const { return span_count_ == 0; }
  // 与 PolynomialTraj 的调用习惯保持一致（Spline 没有额外初始化）。
  void init() {}

  double getTimeSum() const { return duration_; }
  Eigen::Vector3d evaluate(double t) const;
  Eigen::Vector3d evaluateVel(double t) const;
  Eigen::Vector3d evaluateAcc(double t) const;

  /* ---------- 诊断（只读，不参与规划） ---------- */
  const std::vector<Eigen::Vector3d> &points() const { return points_; }
  const std::vector<double> &knotTimes() const { return times_; }
  std::size_t pointCount() const { return points_.size(); }
  std::size_t spanCount() const { return span_count_; }
  double buildMs() const { return build_ms_; }
  // 每段采样到“本段弦”的最大距离，用来发现拐角/短边处的鼓出。
  double maxChordDeviation() const { return max_chord_dev_; }
  double nominalVelocity() const { return nominal_vel_; }
  double rampLength() const { return ramp_length_; }

private:
  double speed(double u) const;
  double speedDerivative(double u) const;
  int spanAtTime(double t) const;
  double paramAtTime(double t, int span) const;
  void solveSecondDerivatives();

  std::vector<Eigen::Vector3d> points_;  // 去重后的输入点
  std::vector<double> u_;                // 弦长参数（米）
  std::vector<double> times_;            // 各节点的累计时间（秒）
  std::vector<Eigen::Vector3d> slope_;   // dP/du
  std::vector<Eigen::Vector3d> second_;  // d²P/du²
  std::size_t span_count_{0};
  double duration_{0.0};
  double nominal_vel_{1.0};
  double ramp_length_{1.0};
  double build_ms_{0.0};
  double max_chord_dev_{0.0};
};

}  // namespace scan_planner

#endif  // TRAJ_UTILS_SPLINE_TRAJ_H_
