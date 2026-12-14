// ============================================================================
// 文件：include/traj_utils/global_trajectory.h
//
// 【这个文件是干什么的】
//   全局参考轨迹的“运行时选择”封装：
//     · polynomial —— 现有的 min-jerk 分段五次多项式（默认，行为不变）；
//     · spline     —— 插值型三次样条（C²、过所有点、O(N) 构建）。
//   两者对外暴露同一组方法（evaluate/evaluateVel/evaluateAcc/getTimeSum/init），
//   因此 GlobalTrajData 以及所有调用点（约 26 处）都不需要区分类型。
//
// 【为什么需要封装】
//   1. 灰度：用参数 manager.global_traj_type 选择实现，出问题改参数重启即可回滚；
//   2. 对比：同一份二进制里两套实现都在，便于 A/B 与回归测试。
// ============================================================================
#ifndef TRAJ_UTILS_GLOBAL_TRAJECTORY_H_
#define TRAJ_UTILS_GLOBAL_TRAJECTORY_H_

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Eigen>

#include <traj_utils/polynomial_traj.h>
#include <traj_utils/spline_traj.h>

namespace scan_planner
{

class GlobalTrajectory
{
public:
  enum class Type
  {
    kPolynomial = 0,
    kSpline = 1,
  };

  static bool typeFromString(const std::string &name, Type *type)
  {
    if (type == nullptr)
      return false;
    if (name == "polynomial")
    {
      *type = Type::kPolynomial;
      return true;
    }
    if (name == "spline")
    {
      *type = Type::kSpline;
      return true;
    }
    return false;
  }

  static const char *typeName(Type type)
  {
    return type == Type::kSpline ? "spline" : "polynomial";
  }

  void setType(Type type) { type_ = type; }
  Type type() const { return type_; }
  const char *typeName() const { return typeName(type_); }

  void setPolynomial(const PolynomialTraj &traj)
  {
    polynomial_ = traj;
    type_ = Type::kPolynomial;
  }

  bool buildSpline(const std::vector<Eigen::Vector3d> &points,
                   double nominal_vel, double ramp_length)
  {
    if (!spline_.build(points, nominal_vel, ramp_length))
      return false;
    type_ = Type::kSpline;
    return true;
  }

  bool empty()
  {
    return type_ == Type::kSpline ? spline_.empty()
                                  : !(polynomial_.getTimeSum() > 0.0);
  }

  void init()
  {
    if (type_ == Type::kPolynomial)
      polynomial_.init();
  }

  double getTimeSum()
  {
    return type_ == Type::kSpline ? spline_.getTimeSum()
                                  : polynomial_.getTimeSum();
  }

  Eigen::Vector3d evaluate(double t)
  {
    return type_ == Type::kSpline ? spline_.evaluate(t)
                                  : polynomial_.evaluate(t);
  }

  Eigen::Vector3d evaluateVel(double t)
  {
    return type_ == Type::kSpline ? spline_.evaluateVel(t)
                                  : polynomial_.evaluateVel(t);
  }

  Eigen::Vector3d evaluateAcc(double t)
  {
    return type_ == Type::kSpline ? spline_.evaluateAcc(t)
                                  : polynomial_.evaluateAcc(t);
  }

  /* ---------- 诊断（只读） ---------- */
  double buildMs() const
  {
    return type_ == Type::kSpline ? spline_.buildMs() : 0.0;
  }
  std::size_t pointCount() const
  {
    return type_ == Type::kSpline ? spline_.pointCount() : 0;
  }
  std::size_t spanCount() const
  {
    return type_ == Type::kSpline ? spline_.spanCount() : 0;
  }
  double maxChordDeviation() const
  {
    return type_ == Type::kSpline ? spline_.maxChordDeviation() : 0.0;
  }

private:
  Type type_{Type::kPolynomial};
  PolynomialTraj polynomial_;
  SplineTraj spline_;
};

}  // namespace scan_planner

#endif  // TRAJ_UTILS_GLOBAL_TRAJECTORY_H_
