// ============================================================================
// 文件：include/bspline_opt/bspline_optimizer.h
//
// 【这个文件是干什么的】
//   定义“B 样条优化器” BsplineOptimizer——整个规划算法的“大脑”。
//   它接过一条粗糙的初始轨迹，通过反复微调控制点，让它同时满足：
//     · 平滑（别抖）
//     · 避障（离障碍远一点）
//     · 可行（别超速、别超加速度）
//
// 【它是怎么“优化”的】
//   把上面三个目标写成一个“代价函数”（越小越好），
//   然后用 L-BFGS 这个数学工具去找一组控制点，让代价最小。
//
// 【什么时候用哪套代价】
//   Rebound（弹开）：初始规划时用，重点是避障 + 平滑 + 可行性
//   Refine（细化）  ：时间拉长之后用，重点是别离原轨迹太远（fitness 项）
//
// 【两个入口函数】
//   BsplineOptimizeTrajRebound / BsplineOptimizeTrajRefine
// ============================================================================
#ifndef _BSPLINE_OPTIMIZER_H_
#define _BSPLINE_OPTIMIZER_H_

#include <Eigen/Eigen>
#include <cstdint>
#include <path_searching/dyn_a_star.h>
#include <bspline_opt/uniform_bspline.h>
#include <plan_env/grid_map.h>
#include <plan_env/replan_failure.h>
#include <rclcpp/rclcpp.hpp>
#include "bspline_opt/lbfgs.hpp"

// Gradient and elastic band optimization

// Input: a signed distance field and a sequence of points
// Output: the optimized sequence of points
// The format of points: N x 3 matrix, each row is a point
namespace scan_planner
{

// ControlPoints：优化过程中用到的控制点信息合集。
// 除了控制点坐标 points，还记录了“每个控制点该往哪个方向被顶开”（避障用）。
  class ControlPoints
  {
  public:
    double clearance;
    int size;
    Eigen::MatrixXd points;
    std::vector<std::vector<Eigen::Vector3d>> base_point; // The point at the start of the direction vector (collision point)
    std::vector<std::vector<Eigen::Vector3d>> direction;  // Direction vector, must be normalized.
    std::vector<bool> flag_temp;                          // A flag that used in many places. Initialize it every time before using it.
    // std::vector<bool> occupancy;

    void resize(const int size_set)
    {
      size = size_set;

      base_point.clear();
      direction.clear();
      flag_temp.clear();
      // occupancy.clear();

      points.resize(3, size_set);
      base_point.resize(size);
      direction.resize(size);
      flag_temp.resize(size);
      // occupancy.resize(size);
    }
  };

  // 失败调试数据：只在 rebound_optimize() 失败且开关打开时填充。
  //   initial_* 是优化前的初始猜测；final_* 是重启耗尽时的最终结果。
  //   *_collision_samples 是沿 B 样条采样、真正被 getInflateOccupancy 判为碰撞的点。
  struct FailureDebug
  {
    bool valid{false};
    uint64_t rid{0};
    double ts{0.1};
    int order{3};
    Eigen::MatrixXd initial_cps;
    Eigen::MatrixXd final_cps;
    std::vector<Eigen::Vector3d> initial_curve;
    std::vector<Eigen::Vector3d> final_curve;
    std::vector<Eigen::Vector3d> initial_collision_samples;
    std::vector<Eigen::Vector3d> final_collision_samples;
  };

// 优化器本体。
  class BsplineOptimizer
  {

  public:
    BsplineOptimizer() {}
    ~BsplineOptimizer() {}

    /* main API */
    void setEnvironment(const GridMap::Ptr &env);
// 读参数：各代价项的权重 lambda、安全距离 dist0、速度/加速度上限等。
    void setParam(rclcpp::Node *node);
    // 【P15】A* 失败时是否用障碍法线兜底（false = 旧行为：这一段没有推出方向）
    bool rebound_fallback_enable_{true};
    // 【z 冻结】关闭优化器对 z 的显式兜底改写：
    //   - z_lift_enable=false：restart 时不再调用 liftCollidingControlPoints()，
    //     不把碰撞控制点沿 +/-z 直接搬走；
    //   - first_cp_escape_z_enable=false：P20 pullFirstControlPointsOut() 只在
    //     水平面（xy）搜索，保持控制点 z 不变。
    // 两者默认关闭；需要恢复旧的“z 兜底”行为时可在参数中显式设 true。
    bool z_lift_enable_{false};
    bool first_cp_escape_z_enable_{false};
    // 【快速验证】A* 失败是否二分重试（false = 每段只跑一次 A*，失败直接失败）
    bool astar_bisection_enable_{true};
    // 【快速验证】A* 最近点方向覆盖：没有交点的碰撞控制点用 A* 路径最近点补方向
    bool astar_nearest_direction_enable_{true};
    // 【2.5D】优先 8 邻域 XY + 参考高度；失败自动回退 3D
    bool astar_2d_enable_{true};
    Eigen::MatrixXd BsplineOptimizeTraj(const Eigen::MatrixXd &points, const double &ts,
                                        const int &cost_function, int max_num_id, int max_time_id);

    /* helper function */

    // required inputs
    void setControlPoints(const Eigen::MatrixXd &points);
    void setBsplineInterval(const double &ts);
    void setCostFunction(const int &cost_function);
    void setTerminateCond(const int &max_num_id, const int &max_time_id);

    // optional inputs
    void setGuidePath(const vector<Eigen::Vector3d> &guide_pt);
    void setWaypoints(const vector<Eigen::Vector3d> &waypts,
                      const vector<int> &waypt_idx); // N-2 constraints at most

    void optimize();

    Eigen::MatrixXd getControlPoints();

    // 【地形速度】运行时速度/加速度限制：只允许在启动基准值之下调整。
    //   与 SCANPlannerManager::setRuntimeLimits() 配套调用，保证
    //   “规划器降速”和“优化器按低速惩罚”始终一致。
    void setRuntimeLimits(double max_vel, double max_acc);
    double baseMaxVel() const { return base_max_vel_; }
    double baseMaxAcc() const { return base_max_acc_; }

// A* 寻路器（由外部注入）。优化器用它来算避障的“顶开方向”。
    AStar::Ptr a_star_;
// 参考点：细化阶段用来把轨迹“拉回”到原轨迹附近（由外部填好）。
    std::vector<Eigen::Vector3d> ref_pts_;

// 【第一步】检查初始轨迹哪些控制点碰到障碍，对碰撞段跑 A*，
// 得到“该往哪个方向把控制点顶出去”，返回 A* 路径（仅作方向参考）。
    std::vector<std::vector<Eigen::Vector3d>> initControlPoints(Eigen::MatrixXd &init_points, bool flag_first_init = true);
    // 【P15】A* 失败时用“障碍面 + 外法线”兜底给出推出方向
    void synthesizeReboundFromObstacle(const std::pair<int, int> &seg);
    // 【P20】前几个固定控制点被占用时，先尝试把它们直接拉出膨胀层再重优化
    bool pullFirstControlPointsOut(int max_id = 3);
// 【第二步（Rebound）】用 L-BFGS 优化控制点：平滑 + 避障 + 可行性。
// 注意：必须先调用 initControlPoints()。
    bool BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts); // must be called after initControlPoints()
// 【细化】在“时间拉长”之后再做一次优化：平滑 + 贴合原轨迹 + 可行性。
    bool BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points, const double ts, Eigen::MatrixXd &optimal_points);

    inline int getOrder(void) { return order_; }

  private:
    GridMap::Ptr grid_map_;

    enum FORCE_STOP_OPTIMIZE_TYPE
    {
      DONT_STOP,
      STOP_FOR_REBOUND,
      STOP_FOR_ERROR
    } force_stop_type_;

    // main input
    // Eigen::MatrixXd control_points_;     // B-spline control points, N x dim
    double bspline_interval_; // B-spline knot span
    Eigen::Vector3d end_pt_;  // end of the trajectory
    // int             dim_;                // dimension of the B-spline
    //
    vector<Eigen::Vector3d> guide_pts_; // geometric guiding path points, N-6
    vector<Eigen::Vector3d> waypoints_; // waypts constraints
    vector<int> waypt_idx_;             // waypts constraints index
                                        //
    int max_num_id_, max_time_id_;      // stopping criteria
    int cost_function_;                 // used to determine objective function
    double start_time_;                 // global time for moving obstacles

    /* optimization parameters */
    int order_;                    // bspline degree
// 代价权重：lambda1 平滑、lambda2 距离(避障)、lambda3 可行性、lambda4 贴合。
// 权重越大，优化时越优先满足对应那一项。
    double lambda1_;               // jerk smoothness weight
    double lambda2_, new_lambda2_; // distance weight
    double lambda3_;               // feasibility weight
    double lambda4_;               // curve fitting
    int a;
    //
// 期望的安全距离：离障碍小于它就会被惩罚，以及速度/加速度上限。
    double dist0_;             // safe distance
    double max_vel_, max_acc_; // dynamic limits
    // 启动时读到的基准值；运行时地形限速只在它下面调，不放大。
    double base_max_vel_{-1.0};
    double base_max_acc_{-1.0};

    int variable_num_;              // optimization variables
    int iter_num_;                  // iteration of the solver
    Eigen::VectorXd best_variable_; //
    double min_cost_;               //

    ControlPoints cps_;
    FailureDebug failure_debug_;
    bool failure_debug_enable_{false};
    // 保存初始控制点，并在失败时采样初始/最终曲线与碰撞点
    void captureFailureDebug(const Eigen::MatrixXd &initial_cps);

    // 最近一次失败的原因（供上层读取）
    ReplanFailure last_failure_{ReplanFailure::NONE};
    // 最近一次 refine_optimize 实际执行的优化轮数（1=首轮即安全，2=用了重试）。
    //   用于验证"加重贴合权重再试一次"这条路径确实被执行到。
    int last_refine_rounds_{0};
    uint64_t diag_rid_{0};
    bool diag_verbose_{false};
    rclcpp::Logger logger_{rclcpp::get_logger("bspline_opt")};

    /* cost function */
    /* calculate each part of cost function with control points q as input */

    static double costFunction(const std::vector<double> &x, std::vector<double> &grad, void *func_data);
    void combineCost(const std::vector<double> &x, vector<double> &grad, double &cost);

    // q contains all control points
// ===== 四个代价项的计算函数（每个都会同时算出“代价”和“梯度”）=====
// calcSmoothnessCost：平滑项（用加加速度 jerk 衡量，越小越平滑）
    void calcSmoothnessCost(const Eigen::MatrixXd &q, double &cost,
                            Eigen::MatrixXd &gradient, bool falg_use_jerk = true);
// calcFeasibilityCost：可行性项（速度/加速度超过上限就惩罚）
    void calcFeasibilityCost(const Eigen::MatrixXd &q, double &cost,
                             Eigen::MatrixXd &gradient);
// calcDistanceCostRebound：避障项（沿 A* 给出的方向把控制点顶离障碍）
    void calcDistanceCostRebound(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient, int iter_num, double smoothness_cost);
// calcFitnessCost：贴合项（只在细化阶段用，把轨迹拉回参考点附近）
    void calcFitnessCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient);
    bool check_collision_and_rebound(void);
    // 【A3】按给定 A* 路径，为段 [first, second] 内的控制点写入 base_point/direction。
    //   契约：flag_temp[j] == true ⇔ direction[j] 非空；返回最后一个真正写入方向的点
    //   （-1 = 本段没有方向，由调用方用障碍法线兜底）。抽成独立函数是为了让这段几何
    //   逻辑只有一份实现，并可用 gtest 直接驱动（见 test_rebound_directions.cpp）。
    int assignReboundDirections(int first, int second,
                                const std::vector<Eigen::Vector3d> &astar_path);
    // 【单测】允许 gtest 构造 ControlPoints 并直接调用 assignReboundDirections。
    friend class BsplineOptimizerTestAccess;
    double estimateSegmentYaw(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    double estimateControlPointYaw(const Eigen::MatrixXd &q, int id) const;

    static int earlyExit(void *func_data, const double *x, const double *g, const double fx, const double xnorm, const double gnorm, const double step, int n, int k, int ls);
// 交给 L-BFGS 的回调：L-BFGS 每走一步都会调用它，问“当前代价多大、梯度朝哪”。
    static double costFunctionRebound(void *func_data, const double *x, double *grad, const int n);
    static double costFunctionRefine(void *func_data, const double *x, double *grad, const int n);

// ===== 两个 L-BFGS 求解流程 =====
// rebound_optimize：反复调用 L-BFGS，找一组控制点让 Rebound 代价最小
    bool rebound_optimize();
// refine_optimize：同上，但用的是 Refine 那套代价（含贴合项）
    bool refine_optimize();
    void combineCostRebound(const double *x, double *grad, double &f_combine, const int n);
    void combineCostRefine(const double *x, double *grad, double &f_combine, const int n);

  public:  // __public_marker_for_getter__
    // 最近一次失败的原因（read-only）
    ReplanFailure lastFailureReason() const { return last_failure_; }
    const FailureDebug &lastFailureDebug() const { return failure_debug_; }
    void setFailureDebugEnable(bool enable) { failure_debug_enable_ = enable; }
    void setDiagContext(uint64_t rid, bool verbose) { diag_rid_ = rid; diag_verbose_ = verbose; }
    void setLogger(const rclcpp::Logger &logger) { logger_ = logger; }
    void clearLastFailure() { last_failure_ = ReplanFailure::NONE; }
    int lastRefineRounds() const { return last_refine_rounds_; }
  private:

    /* for benchmark evaluation only */
  public:
    typedef unique_ptr<BsplineOptimizer> Ptr;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace scan_planner
#endif
