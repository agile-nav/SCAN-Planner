// ============================================================================
// 文件：src/spline_traj.cpp —— 插值型三次样条（自然端点、弦长参数化）实现
//
// 求解：对二阶导 M_i 建立三对角方程（内点），M_0 = M_{n-1} = 0（自然边界），
//       每轴一次 Thomas 消元，O(N)。得到 M 后逐段写成一阶/二阶导与三次多项式。
// 时间：弦长 -> 时间的映射用 Simpson 积分 1/v(u)；v(u) 是名义速度乘首尾
//       smoothstep 斜坡（0.5v -> v），保证速度在节点处连续。
// ============================================================================
#include <traj_utils/spline_traj.h>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace scan_planner
{
namespace
{
// 去重阈值：小于它的相邻点视为重复点（全局路径在拐角处可能有极短边）。
constexpr double kDedupEpsilon = 1e-3;
// 每个弦长区间做时间积分的 Simpson 子区间数。
constexpr int kSimpsonIntervals = 8;
// 计算“到本段弦的最大偏差”时每段的采样数。
constexpr int kDeviationSamples = 8;
}  // namespace

bool SplineTraj::build(const std::vector<Eigen::Vector3d> &points,
                       double nominal_vel, double ramp_length)
{
  const auto t0 = std::chrono::steady_clock::now();

  points_.clear();
  u_.clear();
  times_.clear();
  slope_.clear();
  second_.clear();
  span_count_ = 0;
  duration_ = 0.0;
  build_ms_ = 0.0;
  max_chord_dev_ = 0.0;
  nominal_vel_ = nominal_vel;
  ramp_length_ = std::max(0.0, ramp_length);

  if (!std::isfinite(nominal_vel) || !std::isfinite(ramp_length) ||
      !(nominal_vel > 1e-6))
    return false;

  /* ---------- 去重 + 有效性检查 ---------- */
  for (const auto &p : points)
  {
    if (!p.allFinite())
    {
      points_.clear();
      return false;
    }
    if (points_.empty() || (p - points_.back()).norm() >= kDedupEpsilon)
      points_.push_back(p);
  }
  if (points_.size() < 2)
  {
    points_.clear();
    return false;
  }

  const std::size_t n = points_.size();
  span_count_ = n - 1;

  /* ---------- 弦长参数 ---------- */
  u_.assign(n, 0.0);
  for (std::size_t i = 1; i < n; ++i)
    u_[i] = u_[i - 1] + (points_[i] - points_[i - 1]).norm();
  if (!(u_.back() > 1e-6))
  {
    points_.clear();
    u_.clear();
    span_count_ = 0;
    return false;
  }

  /* ---------- 弦长 -> 时间（Simpson 积分 1/v） ---------- */
  times_.assign(n, 0.0);
  double accumulated = 0.0;
  for (std::size_t i = 0; i + 1 < n; ++i)
  {
    const double h = u_[i + 1] - u_[i];
    double span_time = 0.0;
    for (int k = 0; k < kSimpsonIntervals; ++k)
    {
      const double u0 = u_[i] + h * static_cast<double>(k) / kSimpsonIntervals;
      const double u1 = u_[i] + h * static_cast<double>(k + 1) / kSimpsonIntervals;
      const double um = 0.5 * (u0 + u1);
      span_time += (u1 - u0) / 6.0 *
                   (1.0 / speed(u0) + 4.0 / speed(um) + 1.0 / speed(u1));
    }
    accumulated += span_time;
    times_[i + 1] = accumulated;
  }
  duration_ = times_.back();

  /* ---------- 二阶导（自然边界）与一阶导 ---------- */
  solveSecondDerivatives();

  slope_.assign(span_count_, Eigen::Vector3d::Zero());
  for (std::size_t i = 0; i < span_count_; ++i)
  {
    const double h = u_[i + 1] - u_[i];
    slope_[i] = (points_[i + 1] - points_[i]) / h -
                h * (2.0 * second_[i] + second_[i + 1]) / 6.0;
  }

  /* ---------- 诊断：每段到本段弦的最大偏差 ---------- */
  for (std::size_t i = 0; i < span_count_; ++i)
  {
    const Eigen::Vector3d a = points_[i];
    const Eigen::Vector3d b = points_[i + 1];
    const Eigen::Vector3d ab = b - a;
    const double len2 = ab.squaredNorm();
    const double h = u_[i + 1] - u_[i];
    for (int k = 0; k <= kDeviationSamples; ++k)
    {
      const double x = h * static_cast<double>(k) / kDeviationSamples;
      const Eigen::Vector3d p =
          a + slope_[i] * x + 0.5 * second_[i] * x * x +
          (second_[i + 1] - second_[i]) / (6.0 * h) * x * x * x;
      const double s = len2 > 1e-18
                           ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0)
                           : 0.0;
      max_chord_dev_ = std::max(max_chord_dev_, (p - (a + s * ab)).norm());
    }
  }

  build_ms_ = std::chrono::duration<double, std::milli>(
                  std::chrono::steady_clock::now() - t0)
                  .count();
  return true;
}

void SplineTraj::solveSecondDerivatives()
{
  const std::size_t n = points_.size();
  second_.assign(n, Eigen::Vector3d::Zero());
  if (n < 3)
    return;

  const std::size_t m = n - 2;  // 内点 1..n-2 的二阶导未知量个数
  std::vector<double> h(n - 1);
  for (std::size_t i = 0; i + 1 < n; ++i)
    h[i] = u_[i + 1] - u_[i];

  std::vector<double> rhs_x(m), rhs_y(m), rhs_z(m);
  std::vector<double> diag(m), upper(m), cp(m);
  std::vector<double> dx(m), dy(m), dz(m);

  for (std::size_t k = 0; k < m; ++k)
  {
    const std::size_t i = k + 1;
    rhs_x[k] = 6.0 * ((points_[i + 1].x() - points_[i].x()) / h[i] -
                      (points_[i].x() - points_[i - 1].x()) / h[i - 1]);
    rhs_y[k] = 6.0 * ((points_[i + 1].y() - points_[i].y()) / h[i] -
                      (points_[i].y() - points_[i - 1].y()) / h[i - 1]);
    rhs_z[k] = 6.0 * ((points_[i + 1].z() - points_[i].z()) / h[i] -
                      (points_[i].z() - points_[i - 1].z()) / h[i - 1]);
    diag[k] = 2.0 * (h[i - 1] + h[i]);
    upper[k] = h[i];
  }

  /* Thomas 前向消元 */
  double denom = diag[0];
  cp[0] = (m > 1) ? upper[0] / denom : 0.0;
  dx[0] = rhs_x[0] / denom;
  dy[0] = rhs_y[0] / denom;
  dz[0] = rhs_z[0] / denom;
  for (std::size_t k = 1; k < m; ++k)
  {
    const std::size_t i = k + 1;
    const double lower = h[i - 1];
    denom = diag[k] - lower * cp[k - 1];
    cp[k] = (k + 1 < m) ? upper[k] / denom : 0.0;
    dx[k] = (rhs_x[k] - lower * dx[k - 1]) / denom;
    dy[k] = (rhs_y[k] - lower * dy[k - 1]) / denom;
    dz[k] = (rhs_z[k] - lower * dz[k - 1]) / denom;
  }

  /* 回代 */
  second_[n - 2] = Eigen::Vector3d(dx[m - 1], dy[m - 1], dz[m - 1]);
  for (std::size_t k = m - 1; k-- > 0;)
    second_[k + 1] = Eigen::Vector3d(dx[k], dy[k], dz[k]) -
                     cp[k] * second_[k + 2];
}

double SplineTraj::speed(double u) const
{
  if (ramp_length_ <= 1e-9)
    return nominal_vel_;

  const double length = u_.back();
  auto profile = [this](double s) {
    if (s <= 0.0)
      return 0.5;
    if (s >= ramp_length_)
      return 1.0;
    const double r = s / ramp_length_;
    return 0.5 + 0.5 * (3.0 * r * r - 2.0 * r * r * r);  // smoothstep 0.5 -> 1
  };

  const double product = profile(u) * profile(length - u);
  return nominal_vel_ * std::max(0.5, product);
}

double SplineTraj::speedDerivative(double u) const
{
  if (ramp_length_ <= 1e-9)
    return 0.0;

  const double length = u_.back();
  auto profile = [this](double s) {
    if (s <= 0.0)
      return 0.5;
    if (s >= ramp_length_)
      return 1.0;
    const double r = s / ramp_length_;
    return 0.5 + 0.5 * (3.0 * r * r - 2.0 * r * r * r);
  };
  auto profile_prime = [this](double s) {
    if (s <= 0.0 || s >= ramp_length_)
      return 0.0;
    const double r = s / ramp_length_;
    return 3.0 * r * (1.0 - r) / ramp_length_;
  };

  const double w0 = profile(u);
  const double w1 = profile(length - u);
  if (w0 * w1 <= 0.5)
    return 0.0;  // 落在 max(0.5, ...) 的平台区

  return nominal_vel_ * (profile_prime(u) * w1 - w0 * profile_prime(length - u));
}

int SplineTraj::spanAtTime(double t) const
{
  const int last = static_cast<int>(span_count_) - 1;
  if (t <= times_.front())
    return 0;
  if (t >= times_.back())
    return last;

  int lo = 0;
  int hi = static_cast<int>(times_.size()) - 1;
  while (lo + 1 < hi)
  {
    const int mid = (lo + hi) / 2;
    if (times_[mid] <= t)
      lo = mid;
    else
      hi = mid;
  }
  return lo;
}

double SplineTraj::paramAtTime(double t, int span) const
{
  const double dt = times_[span + 1] - times_[span];
  if (!(dt > 1e-12))
    return u_[span];
  const double s = std::clamp((t - times_[span]) / dt, 0.0, 1.0);
  return u_[span] + s * (u_[span + 1] - u_[span]);
}

Eigen::Vector3d SplineTraj::evaluate(double t) const
{
  if (span_count_ == 0)
    return Eigen::Vector3d::Zero();
  const int i = spanAtTime(t);
  const double h = u_[i + 1] - u_[i];
  const double x = paramAtTime(t, i) - u_[i];
  return points_[i] + slope_[i] * x + 0.5 * second_[i] * x * x +
         (second_[i + 1] - second_[i]) / (6.0 * h) * x * x * x;
}

Eigen::Vector3d SplineTraj::evaluateVel(double t) const
{
  if (span_count_ == 0)
    return Eigen::Vector3d::Zero();
  const int i = spanAtTime(t);
  const double h = u_[i + 1] - u_[i];
  const double u = paramAtTime(t, i);
  const double x = u - u_[i];
  const Eigen::Vector3d d1 =
      slope_[i] + second_[i] * x + (second_[i + 1] - second_[i]) / (2.0 * h) * x * x;
  return d1 * speed(u);
}

Eigen::Vector3d SplineTraj::evaluateAcc(double t) const
{
  if (span_count_ == 0)
    return Eigen::Vector3d::Zero();
  const int i = spanAtTime(t);
  const double h = u_[i + 1] - u_[i];
  const double u = paramAtTime(t, i);
  const double x = u - u_[i];
  const double v = speed(u);
  const double dv = speedDerivative(u);
  const Eigen::Vector3d d1 =
      slope_[i] + second_[i] * x + (second_[i + 1] - second_[i]) / (2.0 * h) * x * x;
  const Eigen::Vector3d d2 =
      second_[i] + (second_[i + 1] - second_[i]) / h * x;
  return d2 * (v * v) + d1 * (dv * v);
}

}  // namespace scan_planner
