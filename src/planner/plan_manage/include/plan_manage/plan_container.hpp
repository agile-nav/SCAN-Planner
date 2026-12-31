// ============================================================================
// 文件：include/plan_manage/plan_container.hpp
//
// 【这个文件是干什么的】
//   定义几个“数据结构”（用来装数据的盒子），供规划过程传递信息。
//   本文件里没有算法，只是说明“数据长什么样”。
//
// 【三个盒子】
//   1. GlobalTrajData —— “全局参考轨迹”的数据盒子
//   2. PlanParameters —— “参数盒子”（物理限制、耗时统计）
//   3. LocalTrajData  —— “局部轨迹盒子”（当前真正在执行的短轨迹）
//
// 【一句话区分“全局”和“局部”】
//   全局 = 大方向（从起点到终点怎么走，用多项式表示，比较粗糙）；
//   局部 = 当前这一小段真正被执行的平滑轨迹（用 B 样条表示，会不断重算）。
// ============================================================================
#ifndef _PLAN_CONTAINER_H_
#define _PLAN_CONTAINER_H_

#include <Eigen/Eigen>
#include <chrono>
#include <cstddef>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>

#include <bspline_opt/uniform_bspline.h>
#include <traj_utils/global_trajectory.h>

using std::vector;

namespace scan_planner
{

  // ----------------------------------------------------------------
  // GlobalTrajData：全局参考轨迹的数据盒子
  // 内容：起点到终点的大方向轨迹，以及它的时长/起始时间。
  // ----------------------------------------------------------------
  class GlobalTrajData
  {
  private:
  public:
    // 全局轨迹本体：polynomial(min-jerk 多项式) 或 spline(插值三次样条)，
    // 由 manager.global_traj_type 选择，见 traj_utils/global_trajectory.h
    GlobalTrajectory global_traj_;
    // 局部轨迹的 [位置, 速度, 加速度] 三条 B 样条
    vector<UniformBspline> local_traj_;

    // 全局轨迹总时长（秒）
    double global_duration_;
    rclcpp::Time global_start_time_;
    // 局部轨迹在全局时间轴上的起止时刻（用来判断“现在该用局部还是全局轨迹”）
    double local_start_time_, local_end_time_;
    double time_increase_;
    double last_time_inc_;
    // 上次取“局部目标点”时，全局轨迹已经推进到的时间
    double last_progress_time_;

    GlobalTrajData(/* args */) {}

    ~GlobalTrajData() {}

    // 判断：局部轨迹是不是已经走到全局终点附近了（差 0.1 秒以内算到达）
    bool localTrajReachTarget() { return fabs(local_end_time_ - global_duration_) < 0.1; }

    // 设置一条新的全局轨迹，并把所有“局部时间”状态清零（相当于重新开始）
    void setGlobalTraj(const GlobalTrajectory &traj, const rclcpp::Time &time)
    {
      global_traj_ = traj;
      global_traj_.init();
      global_duration_ = global_traj_.getTimeSum();
      global_start_time_ = time;

      local_traj_.clear();
      local_start_time_ = -1;
      local_end_time_ = -1;
      time_increase_ = 0.0;
      last_time_inc_ = 0.0;
      last_progress_time_ = 0.0;
    }

    // 把某一段局部 B 样条记录进来（同时对它求导得到速度和加速度两条样条）
    void setLocalTraj(UniformBspline traj, double local_ts, double local_te, double time_inc)
    {
      local_traj_.resize(3);
      local_traj_[0] = traj;
      local_traj_[1] = local_traj_[0].getDerivative();
      local_traj_[2] = local_traj_[1].getDerivative();

      local_start_time_ = local_ts;
      local_end_time_ = local_te;
      global_duration_ += time_inc;
      time_increase_ += time_inc;
      last_time_inc_ = time_inc;
    }

    // 问：“在时间 t 时，我应该在哪？”
    // 规则：落在局部轨迹时间段内就用局部样条，时间段外就退回全局多项式。
    Eigen::Vector3d getPosition(double t)
    {
      if (t >= -1e-3 && t <= local_start_time_)
      {
        return global_traj_.evaluate(t - time_increase_ + last_time_inc_);
      }
      else if (t >= local_end_time_ && t <= global_duration_ + 1e-3)
      {
        return global_traj_.evaluate(t - time_increase_);
      }
      else
      {
        double tm, tmp;
        local_traj_[0].getTimeSpan(tm, tmp);
        return local_traj_[0].evaluateDeBoor(tm + t - local_start_time_);
      }
    }

    // 问：“在时间 t 时，我的速度是多少？”（规则同上）
    Eigen::Vector3d getVelocity(double t)
    {
      if (t >= -1e-3 && t <= local_start_time_)
      {
        return global_traj_.evaluateVel(t);
      }
      else if (t >= local_end_time_ && t <= global_duration_ + 1e-3)
      {
        return global_traj_.evaluateVel(t - time_increase_);
      }
      else
      {
        double tm, tmp;
        local_traj_[0].getTimeSpan(tm, tmp);
        return local_traj_[1].evaluateDeBoor(tm + t - local_start_time_);
      }
    }

    // 问：“在时间 t 时，我的加速度是多少？”（规则同上）
    Eigen::Vector3d getAcceleration(double t)
    {
      if (t >= -1e-3 && t <= local_start_time_)
      {
        return global_traj_.evaluateAcc(t);
      }
      else if (t >= local_end_time_ && t <= global_duration_ + 1e-3)
      {
        return global_traj_.evaluateAcc(t - time_increase_);
      }
      else
      {
        double tm, tmp;
        local_traj_[0].getTimeSpan(tm, tmp);
        return local_traj_[2].evaluateDeBoor(tm + t - local_start_time_);
      }
    }

    // get Bspline parameterization data of a local trajectory within a sphere
    // start_t: start time of the trajectory
    // dist_pt: distance between the discretized points
    // 把全局轨迹上“从 start_t 开始、长度约 des_radius 的一段”离散成一串点，
    // 并给出这段起点/终点的速度与加速度。后面用它来重新拟合 B 样条。
    void getTrajByRadius(const double &start_t, const double &des_radius, const double &dist_pt,
                         vector<Eigen::Vector3d> &point_set, vector<Eigen::Vector3d> &start_end_derivative,
                         double &dt, double &seg_duration)
    {
      double seg_length = 0.0; // length of the truncated segment
      double seg_time = 0.0;   // duration of the truncated segment
      double radius = 0.0;     // distance to the first point of the segment

      double delta = 0.2;
      Eigen::Vector3d first_pt = getPosition(start_t); // first point of the segment
      Eigen::Vector3d prev_pt = first_pt;              // previous point
      Eigen::Vector3d cur_pt;                          // current point

      // go forward until the traj exceed radius or global time

      while (radius < des_radius && seg_time < global_duration_ - start_t - 1e-3)
      {
        seg_time += delta;
        seg_time = min(seg_time, global_duration_ - start_t);

        cur_pt = getPosition(start_t + seg_time);
        seg_length += (cur_pt - prev_pt).norm();
        prev_pt = cur_pt;
        radius = (cur_pt - first_pt).norm();
      }

      // get parameterization dt by desired density of points
      int seg_num = floor(seg_length / dist_pt);

      // get outputs

      seg_duration = seg_time; // duration of the truncated segment
      dt = seg_time / seg_num; // time difference between two points

      for (double tp = 0.0; tp <= seg_time + 1e-4; tp += dt)
      {
        cur_pt = getPosition(start_t + tp);
        point_set.push_back(cur_pt);
      }

      start_end_derivative.push_back(getVelocity(start_t));
      start_end_derivative.push_back(getVelocity(start_t + seg_time));
      start_end_derivative.push_back(getAcceleration(start_t));
      start_end_derivative.push_back(getAcceleration(start_t + seg_time));
    }

    // get Bspline parameterization data of a fixed duration local trajectory
    // start_t: start time of the trajectory
    // duration: time length of the segment
    // seg_num: discretized the segment into *seg_num* parts
    // 与上面类似，但用“固定时长 duration + 固定分段数 seg_num”来离散。
    void getTrajByDuration(double start_t, double duration, int seg_num,
                           vector<Eigen::Vector3d> &point_set,
                           vector<Eigen::Vector3d> &start_end_derivative, double &dt)
    {
      dt = duration / seg_num;
      Eigen::Vector3d cur_pt;
      for (double tp = 0.0; tp <= duration + 1e-4; tp += dt)
      {
        cur_pt = getPosition(start_t + tp);
        point_set.push_back(cur_pt);
      }

      start_end_derivative.push_back(getVelocity(start_t));
      start_end_derivative.push_back(getVelocity(start_t + duration));
      start_end_derivative.push_back(getAcceleration(start_t));
      start_end_derivative.push_back(getAcceleration(start_t + duration));
    }
  };

  // ----------------------------------------------------------------
  // PlanParameters：参数盒子（物理限制 + 各阶段耗时统计）
  // ----------------------------------------------------------------
  struct PlanParameters
  {
    /* planning algorithm parameters */
    // 物理限制：最大速度、最大加速度、最大加加速度（jerk）
    double max_vel_, max_acc_, max_jerk_; // physical limits
    double vel_tolerance_, acc_tolerance_;
    // 相邻两个 B 样条控制点之间的距离（决定轨迹的“精细程度”）
    double ctrl_pt_dist;                  // distance between adjacient B-spline control points
    // 全局引导空间采样自适应参数：只改空间步长，ts 不变。
    int guide_min_points_{8};
    int guide_max_points_{40};
    double guide_min_step_{0.05};
    double guide_max_step_{0.50};
    // guide 起点 0.5 m 偏移混合开关；false = 直接取全局路径投影点作为起点。
    bool guide_start_blend_enable_{false};
    // mode3 guide 的前方 M 参考点混合参数：
    //   M 至少在投影前方 min_lookahead 处选取；
    //   max_angle 用于按横向偏差放大前视距离；
    //   weight_power 为参考点向实际起点偏移的衰减指数。
    double forward_rejoin_min_lookahead_{0.1};
    double forward_rejoin_max_angle_rad_{30.0 * 3.14159265358979323846 / 180.0};
    double forward_rejoin_weight_power_{2.0};
    // mode3 局部初始路径策略
    bool reuse_previous_traj_{true};
    // random 初始路径的侧向安全选边：
    //   沿起点->目标横向量两侧到膨胀障碍的可用宽度，只允许能容纳
    //   max_offset + margin 的侧；两侧都不足时选较宽侧并压缩随机幅度。
    bool random_side_select_enable_{true};
    // 随机偏移后，随机中点所在侧还必须额外保留的侧向净空（米）。
    // 机器人半径已经在地图膨胀层里，这里不要再重复扣减。
    double random_side_margin_{0.2};
    // 全局参考路径点数预算：0=关闭；>=20 生效。
    //   在 planGlobalTrajWaypoints / planGlobalTraj 里、minSnapTraj 之前做
    //   预算内 Douglas-Peucker 保形抽稀，防止稠密长路径把单线程执行器阻塞到分钟级。
    int global_path_max_points_{80};
    // 抽稀后至少保留的段数（>=9）。避免首尾 time *= 2 在小段数下把总时长放大。
    int global_path_min_segments_{40};
    // DP 初始最大偏差(m)；预算不够时自动放大。楼梯场景可调小到 0.10~0.15。
    double global_path_simplify_deviation_{0.25};
    double feasibility_tolerance_;        // permitted ratio of vel/acc exceeding limits
    double planning_horizon_;
    // 时间重分配上限：ratio 超过它说明几何路径本身不可执行，直接拒绝而不是无限拉长时间
    double max_time_stretch_{2.0};
    // 细化后轨迹起点与规划起点的最大允许偏差 [m]
    double max_head_mismatch_{0.30};

    /* processing time */
    // 下面是各阶段的耗时统计（仅用于调试/性能观察，不影响规划结果）
    double time_search_ = 0.0;
    double time_optimize_ = 0.0;
    double time_adjust_ = 0.0;
  };

  // ----------------------------------------------------------------
  // GlobalPathTiming：一次外部全局路径构建的可选耗时采样（仅观测）
  //   path_begin  = 进入 pathCallback()
  //   solver_begin/solver_end = minSnapTraj() 或 buildSpline() 调用前后
  //   总耗时由 FSM 在 pathCallback() 返回前用 path_begin 计算。
  // ----------------------------------------------------------------
  struct GlobalPathTiming
  {
    bool solver_called{false};
    std::chrono::steady_clock::time_point path_begin{};
    std::chrono::steady_clock::time_point solver_begin{};
    std::chrono::steady_clock::time_point solver_end{};
    std::string global_type;
    std::string solver;
    std::size_t input_points{0};
    std::size_t prepared_points{0};
    std::size_t solver_points{0};
    std::size_t solver_segments{0};
  };

  // ----------------------------------------------------------------
  // LocalTrajData：局部轨迹盒子（当前真正被机器人执行的那条短轨迹）
  // ----------------------------------------------------------------
  struct LocalTrajData
  {
    /* info of generated traj */

    // 轨迹编号：每重新规划一次就 +1
    int traj_id_;
    // 这条局部轨迹的总时长（秒）
    double duration_;
    double global_time_offset; // This is because when the local traj finished and is going to switch back to the global traj, the global traj time is no longer matches the world time.
    // 这条局部轨迹的开始时刻。用它算“已经走了多久”：t = 现在 - start_time_
    rclcpp::Time start_time_;
    Eigen::Vector3d start_pos_;
    // 位置 / 速度 / 加速度 三条 B 样条（速度=位置求导，加速度=速度求导）
    UniformBspline position_traj_, velocity_traj_, acceleration_traj_;
  };

} // namespace scan_planner

#endif
