// ============================================================================
// 文件：src/dyn_a_star.cpp —— A* 寻路算法的实现
//
// 【一句话说明白 A* 在干嘛】
//   把地图切成小格子，从起点开始一层层往外“扩散”，
//   每次优先扩展“看起来最有希望最快到终点”的格子，直到碰到终点；
//   然后顺着“我是从哪来的”倒推出一条路径。
//
// 【本项目特有的两点】
//   1. 只在水平面 XY 上做八方向搜索，节点高度 z 由调用方传入的参考折线按 XY 查询；
//   2. 查障碍时带朝向 yaw（因为机器人是前后两个圆柱）。
//
// 【建议阅读顺序】
//   initGridMap → AstarSearch（核心）→ retrievePath（倒推路径）
// ============================================================================
#include "path_searching/dyn_a_star.h"
#include "path_searching/reference_height.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>

using namespace std;
using namespace Eigen;

// 析构函数：释放 initGridMap 里 new 出来的所有搜索节点，防止内存泄漏。
AStar::~AStar()
{
    // 三层循环遍历整个搜索池，逐个节点释放
    for (int i = 0; i < POOL_SIZE_(0); i++)
        for (int j = 0; j < POOL_SIZE_(1); j++)
            for (int k = 0; k < POOL_SIZE_(2); k++)
                // 释放这个格子上的搜索节点
                delete GridNodeMap_[i][j][k];
}

// 初始化搜索空间：
//   - 记住地图指针（后面用它查障碍）
//   - 分配 pool_size 大小的三维数组，每个格子放一个 GridNode
void AStar::initGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size)
{
    // 保存搜索池大小；把池子正中间记为“中心索引”
    POOL_SIZE_ = pool_size;
    CENTER_IDX_ = pool_size / 2;

    // 分配一个三维指针数组（每个格子对应一个搜索节点）
    GridNodeMap_ = new GridNodePtr **[POOL_SIZE_(0)];
    // C++ 里三维动态数组要一层一层手动分配
    for (int i = 0; i < POOL_SIZE_(0); i++)
    {
        GridNodeMap_[i] = new GridNodePtr *[POOL_SIZE_(1)];
        for (int j = 0; j < POOL_SIZE_(1); j++)
        {
            GridNodeMap_[i][j] = new GridNodePtr[POOL_SIZE_(2)];
            for (int k = 0; k < POOL_SIZE_(2); k++)
            {
                // 每个格子创建一个搜索节点
                GridNodeMap_[i][j][k] = new GridNode;
            }
        }
    }

    // 保存地图指针，搜索时用它查“这里是不是障碍”
    grid_map_ = occ_map;

    // 【verify-2039d24】影子标记数组按搜索池总格数一次性分配，之后零分配。
    ensureBlockedStampCapacity(POOL_SIZE_(0) * POOL_SIZE_(1) * POOL_SIZE_(2));
}

// 【verify-2039d24】确保影子标记数组足够大。幂等，可重复调用。
//   语义：blocked_stamp_[线性索引] 存"本格最近一次被障碍挡住时的轮次低 16 位"。
//   与 rounds_ 的低 16 位相等 ⇒ 本格本轮被挡过。用 uint16 是为了让 100 万格
//   只占 2 MB；轮次每 65536 次回绕一次，回绕后可能把"很旧的一次挡"误当成
//   本轮，但那只影响计数、不影响搜索行为，且需 65536 轮才会发生一次。
void AStar::ensureBlockedStampCapacity(int n)
{
    if (n <= 0) return;
    if (blocked_stamp_capacity_ >= n) return;
    blocked_stamp_.assign(static_cast<size_t>(n), 0);
    blocked_stamp_capacity_ = n;
}

// 启发函数：估计“从当前格子还要走多远才到终点”。
// 这里用对角距离（允许斜着走时的最短距离），估计得越准，A* 搜得越快。
double AStar::getDiagHeu(GridNodePtr node1, GridNodePtr node2)
{
    // 两个格子在 x、y、z 三个方向上的距离
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    double h = 0.0;
    // 对角距离公式：先尽量走“三个方向同时前进”的斜步
    int diag = min(min(dx, dy), dz);
    dx -= diag;
    dy -= diag;
    dz -= diag;

    // 哪个方向先归零，就用对应的那组公式计算剩余距离
    if (dx == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
    }
    if (dy == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
    }
    if (dz == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
    }
    return h;
}

// 曼哈顿距离（只能横竖走时的距离）。本文件里没被使用。
double AStar::getManhHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    return dx + dy + dz;
}

// 欧氏直线距离。本文件里没被使用。
double AStar::getEuclHeu(GridNodePtr node1, GridNodePtr node2)
{
    return (node2->index - node1->index).norm();
}

// 找到终点后，顺着 cameFrom 一路往回走，得到整条路径（此时是“终点→起点”的顺序）。
// 返回 false 表示 cameFrom 链异常（成环或长度超过搜索池），此时不返回半条路径。
bool AStar::retrievePath(GridNodePtr current, vector<GridNodePtr> &path)
{
    path.clear();
    if (current == nullptr)
    {
        RCLCPP_WARN(logger_,
                    "[astar] event=path_cycle rid=%llu seg=%d reason=null_node path_len=0 limit=%zu",
                    static_cast<unsigned long long>(diag_rid_), diag_seg_,
                    static_cast<size_t>(POOL_SIZE_(0)) * POOL_SIZE_(1) * POOL_SIZE_(2));
        return false;
    }

    const size_t max_path = static_cast<size_t>(POOL_SIZE_(0)) * POOL_SIZE_(1) * POOL_SIZE_(2);
    unordered_set<GridNodePtr> visited;
    visited.reserve(std::min<size_t>(max_path, 1024));

    while (current != nullptr)
    {
        // cameFrom 链只能沿父节点前进；重复访问同一节点说明链成环。
        if (!visited.insert(current).second)
        {
            RCLCPP_WARN(logger_,
                        "[astar] event=path_cycle rid=%llu seg=%d path_len=%zu limit=%zu node=(%d,%d,%d)",
                        static_cast<unsigned long long>(diag_rid_), diag_seg_,
                        path.size(), max_path,
                        current->index(0), current->index(1), current->index(2));
            path.clear();
            return false;
        }

        // 无环时，路径最多覆盖搜索池中的每个节点一次。
        if (path.size() >= max_path)
        {
            RCLCPP_WARN(logger_,
                        "[astar] event=path_too_long rid=%llu seg=%d path_len=%zu limit=%zu node=(%d,%d,%d)",
                        static_cast<unsigned long long>(diag_rid_), diag_seg_,
                        path.size(), max_path,
                        current->index(0), current->index(1), current->index(2));
            path.clear();
            return false;
        }

        path.push_back(current);
        current = current->cameFrom;
    }

    return true;
}

// 把世界坐标转成格子坐标；如果起点或终点正好落在障碍里，
// 就沿着“起点→终点”方向把它往外挪，直到挪到空地上为止。
bool AStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt, Vector3i &start_idx, Vector3i &end_idx)
{
    // 先把世界坐标转成格子坐标；超出搜索范围就直接失败
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;
    // 【P14】起终点落在同一格 → 这一段是退化的：A* 会“秒成功”却只返回 1 个点的路径，
    // 调用方随即报 “A-star path has fewer than 2 points” 并丢掉这一段。直接判失败更诚实。
    if (start_idx(0) == end_idx(0) && start_idx(1) == end_idx(1) && start_idx(2) == end_idx(2))
    {
        static int same_cell_cnt = 0;
        if (++same_cell_cnt % 20 == 1)
            RCLCPP_WARN(logger_,
                        "[astar] event=degenerate rid=%llu seg=%d cell=(%.2f,%.2f,%.2f)",
                        static_cast<unsigned long long>(diag_rid_), diag_seg_,
                        start_pt(0), start_pt(1), start_pt(2));
        return false;
    }

    // 起点指向终点的方向（用来算朝向，也用来把点往外挪）
    Eigen::Vector3d start_to_end = end_pt - start_pt;
    const double seg_len = start_to_end.norm();   // 【P14】段长：用于限制“朝终点方向”的挪动距离
    if (seg_len < 1e-6)
        return false;
    // 这条搜索路径的朝向 —— 查障碍时要带上朝向
    const double path_yaw = std::atan2(start_to_end(1), start_to_end(0));
    start_to_end.normalize();

    // 检查起点是否正好落在障碍里
    // 【诊断】清空上一次的起点/终点挪动距离
    last_start_adjust_ = 0.0;
    last_end_adjust_ = 0.0;
    int occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
    if (occ)
    {
        // 起点落在被占的格子里。最常见的原因是机器人自身位置就在自己的膨胀层内
        // （脚边点云 / 贴身墙面）。旧实现只沿"背离终点"方向退格，这种情况会越退越深，
        // 一直退出搜索池 → Coord2Index 失败 → INIT_ERR → 整条优化被放弃。
        // 现在改成多方向脱困：先试朝终点方向，再试反方向，最后绕起点做环状搜索，
        // 全部限制在 kMaxOffset 米以内。
        constexpr double kMaxOffset = 1.5; // [m] 起点最多允许挪多远
        const int k_max = std::max(1, static_cast<int>(std::ceil(kMaxOffset / step_size_)));
        bool found = false;
        Eigen::Vector3d escaped_pt = start_pt;
        Vector3i escaped_idx = start_idx;

        // 试一个候选点：必须落在搜索池内，且不在障碍里（-1 表示出地图，同样不可用）
        auto try_candidate = [&](const Eigen::Vector3d &cand) -> bool {
            Vector3i cand_idx;
            if (!Coord2Index(cand, cand_idx)) // 出了搜索池
                return false;
            // 【P14】不要把起点挪到“终点所在的那一格”：否则就是上面那个退化情况
            if (cand_idx(0) == end_idx(0) && cand_idx(1) == end_idx(1) && cand_idx(2) == end_idx(2))
                return false;
            if (checkOccupancy(Index2Coord(cand_idx), path_yaw) != 0)
                return false;
            escaped_pt = cand;
            escaped_idx = cand_idx;
            return true;
        };

        // (1) 先朝终点方向挪（机器人贴着自己膨胀层时，前方通常是空的）。
        //     但最多只挪“段长的 80%” —— 否则短段会被挪到终点那一格，造成起终同格的退化。
        const int k_fwd = std::min(k_max, static_cast<int>(std::floor(0.8 * seg_len / step_size_)));
        for (int k = 1; k <= k_fwd && !found; ++k)
            found = try_candidate(start_pt + start_to_end * (step_size_ * k));
        // (2) 再朝反方向挪（保留旧行为，但加了距离上限）
        for (int k = 1; k <= k_max && !found; ++k)
            found = try_candidate(start_pt - start_to_end * (step_size_ * k));
        // (3) 最后绕起点在水平面内做环状搜索
        for (int k = 1; k <= k_max && !found; ++k)
        {
            for (int a = 0; a < 8 && !found; ++a)
            {
                const double ang = a * M_PI / 4.0;
                const Eigen::Vector3d dir(std::cos(ang), std::sin(ang), 0.0);
                found = try_candidate(start_pt + dir * (step_size_ * k));
            }
        }

        if (!found)
        {
            RCLCPP_WARN(logger_,
                        "[astar] event=start_escape_failed rid=%llu seg=%d radius=%.2fm pos=(%.2f,%.2f,%.2f)",
                        static_cast<unsigned long long>(diag_rid_), diag_seg_, kMaxOffset,
                        start_pt(0), start_pt(1), start_pt(2));
            return false;
        }

        // 脱困成功。偶尔打一条日志，便于统计"起点被推出膨胀层"的频率与距离
        static int escape_cnt = 0;
        if (++escape_cnt % 50 == 1)
            RCLCPP_INFO(logger_,
                        "[astar] event=start_escape rid=%llu seg=%d dist=%.2fm",
                        static_cast<unsigned long long>(diag_rid_), diag_seg_,
                        (escaped_pt - start_pt).norm());

        last_start_adjust_ = (escaped_pt - start_pt).norm();
        start_pt = escaped_pt;
        start_idx = escaped_idx;
    }

    // 终点同理：如果落在障碍里，多方向脱困（与起点对称）
    const Eigen::Vector3d end_pt_input = end_pt;   // 【诊断】终点被挪动前的坐标
    occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
    if (occ)
    {
        constexpr double k_end_max_offset = 1.5; // [m] 终点最多允许挪多远
        const int k_end_max = std::max(1, static_cast<int>(std::ceil(k_end_max_offset / step_size_)));
        bool found = false;
        Eigen::Vector3d escaped_end_pt = end_pt;
        Vector3i escaped_end_idx = end_idx;

        auto try_end_candidate = [&](const Eigen::Vector3d &cand) -> bool {
            Vector3i cand_idx;
            if (!Coord2Index(cand, cand_idx)) // 出了搜索池
                return false;
            // 不要把终点挪到起点那一格，避免起终同格的退化
            if (cand_idx == start_idx)
                return false;
            if (checkOccupancy(Index2Coord(cand_idx), path_yaw) != 0)
                return false;
            escaped_end_pt = cand;
            escaped_end_idx = cand_idx;
            return true;
        };

        // (1) 先往起点方向退（终点被包住时，通常最近自由格在来路）
        for (int k = 1; k <= k_end_max && !found; ++k)
            found = try_end_candidate(end_pt - start_to_end * (step_size_ * k));
        // (2) 再向外推
        for (int k = 1; k <= k_end_max && !found; ++k)
            found = try_end_candidate(end_pt + start_to_end * (step_size_ * k));
        // (3) 最后绕终点在水平面内做环状搜索
        for (int k = 1; k <= k_end_max && !found; ++k)
        {
            for (int a = 0; a < 8 && !found; ++a)
            {
                const double ang = a * M_PI / 4.0;
                const Eigen::Vector3d dir(std::cos(ang), std::sin(ang), 0.0);
                found = try_end_candidate(end_pt + dir * (step_size_ * k));
            }
        }

        if (!found)
        {
            RCLCPP_WARN(logger_,
                        "[astar] event=end_escape_failed rid=%llu seg=%d radius=%.2fm pos=(%.2f,%.2f,%.2f)",
                        static_cast<unsigned long long>(diag_rid_), diag_seg_, k_end_max_offset,
                        end_pt(0), end_pt(1), end_pt(2));
            return false;
        }

        static int end_escape_cnt = 0;
        if (++end_escape_cnt % 50 == 1)
            RCLCPP_INFO(logger_,
                        "[astar] event=end_escape rid=%llu seg=%d dist=%.2fm",
                        static_cast<unsigned long long>(diag_rid_), diag_seg_,
                        (escaped_end_pt - end_pt).norm());
        end_pt = escaped_end_pt;
        end_idx = escaped_end_idx;
    }

    // 【诊断】记录终点被挪动的距离（0=没挪）
    last_end_adjust_ = (end_pt - end_pt_input).norm();
    return true;
}

// ==========================================================================
// 【核心】AstarSearch：真正执行搜索的地方。
//   1. 把起点/终点转成格子坐标（必要时从障碍里挪出来）
//   2. 节点高度 z 由 height_reference_ 按 XY 查询，搜索只在 XY 平面扩展
//   3. 把起点放进待扩展队列
//   4. 循环：每次取出 fScore 最小的格子，向周围 8 个方向扩展
//   5. 碰到终点 → 倒推路径返回 SUCCESS；超过 0.2 秒或搜完 → 返回失败
// ==========================================================================
ASTAR_RET AStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt)
{
    return runSearch(step_size, start_pt, end_pt);
}

ASTAR_RET AStar::runSearch(const double step_size, Vector3d start_pt, Vector3d end_pt)
{
    // 记下开始时间（用于后面的超时判断）
    const auto time_1 = std::chrono::steady_clock::now();
    // 轮次 +1：用来区分本次和上次搜索，避免每次都清空所有节点
    ++rounds_;
    // 【verify-2039d24】本次搜索的反事实计数清零；结束时打一条汇总
    would_drop_this_search_ = 0;

    // 【必须】清空待扩展队列。
    //   上一次搜索若以 SUCCESS 提前返回、或因超时返回 SEARCH_ERR，openSet_ 里
    //   仍留着没取完的节点，而它们的 state/rounds/gScore 都是上一轮的。
    //   主循环从 top() 取 current 时**不校验 rounds_**（只有扩展邻居时才校验），
    //   于是残留节点会被当成"本轮的当前节点"继续扩展；若它恰好等于新终点，
    //   还会直接误判 SUCCESS 并沿旧 cameFrom 链倒推出错误路径。
    //   节点结构体自带 rounds_ 机制（无需 O(pool) 清零），但队列必须显式清空。
    openSet_ = std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator>();

    // 没有参考高度就无法按当前全局参考路径确定碰撞查询层。这里必须显式失败，
    // 不能静默退回旧的起终点线性插值或固定 z。
    if (height_reference_.size() < 2)
    {
        gridPath_.clear();
        RCLCPP_ERROR(logger_,
                     "[astar] event=missing_height_reference rid=%llu seg=%d points=%zu",
                     static_cast<unsigned long long>(diag_rid_), diag_seg_, height_reference_.size());
        return ASTAR_RET::INIT_ERR;
    }

    // 记录格子边长、其倒数，以及搜索中心（起点与终点的中点）
    // 【z 端点诊断】A* 起终点使用传入 z，其余节点按 XY 查参考高度。
    //   对比端点 z 与该 XY 的参考高度，用于确认候选控制点是否来自另一高度层。
    {
      const double start_ref_z =
          referenceHeightAtXY(height_reference_, start_pt.head<2>());
      const double end_ref_z =
          referenceHeightAtXY(height_reference_, end_pt.head<2>());
      RCLCPP_INFO(logger_,
                  "[astar] event=z_endpoint rid=%llu seg=%d "
                  "start=(%.3f,%.3f,%.3f) start_ref_z=%.3f start_dz=%+.3f "
                  "end=(%.3f,%.3f,%.3f) end_ref_z=%.3f end_dz=%+.3f",
                  static_cast<unsigned long long>(diag_rid_), diag_seg_,
                  start_pt(0), start_pt(1), start_pt(2), start_ref_z,
                  start_pt(2) - start_ref_z,
                  end_pt(0), end_pt(1), end_pt(2), end_ref_z,
                  end_pt(2) - end_ref_z);
    }

    step_size_ = step_size;
    inv_step_size_ = 1 / step_size;
    center_ = (start_pt + end_pt) / 2;

    Vector3i start_idx, end_idx;
    // 把起终点转成格子坐标（必要时从障碍里挪出来）
    if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx))
    {
        RCLCPP_WARN(logger_,
                    "[astar] event=init_err rid=%llu seg=%d start=(%.2f,%.2f,%.2f) adj_s=%.2fm "
                    "end=(%.2f,%.2f,%.2f) adj_e=%.2fm pool=±%.2fm",
                    static_cast<unsigned long long>(diag_rid_), diag_seg_,
                    start_pt(0), start_pt(1), start_pt(2), last_start_adjust_,
                    end_pt(0), end_pt(1), end_pt(2), last_end_adjust_,
                    POOL_SIZE_(0) * step_size_ * 0.5);
        // 起终点有问题 → 返回“初始化错误”
        return ASTAR_RET::INIT_ERR;
    }

    // 只保留 XY 扩展；z 是查询量，不是搜索自由度。
    // 高度参考由 planner_manager 每个规划周期从当前全局参考轨迹采样后传入。
    constexpr double kZStepWeight = 0.5;    // 每走一格 z 的额外代价
    constexpr double kSlopeWeight = 0.5;    // 坡度平方惩罚

    // 每个搜索节点的 z：起终点用实际输入 z，其余节点按 XY 查参考高度。
    // 这样 A* 的碰撞查询高度与当前全局参考轨迹一致，同时不扩大搜索维度。
    auto heightIndexAtXY = [&](int x_idx, int y_idx) -> int {
      if (x_idx == end_idx(0) && y_idx == end_idx(1))
        return end_idx(2);
      if (x_idx == start_idx(0) && y_idx == start_idx(1))
        return start_idx(2);

      const Eigen::Vector3d sample =
          Index2Coord(Eigen::Vector3i(x_idx, y_idx, start_idx(2)));
      const double z = referenceHeightAtXY(height_reference_, sample.head<2>());
      const int z_idx =
          static_cast<int>(std::floor((z - center_(2)) * inv_step_size_ + 0.5)) + CENTER_IDX_(2);
      return std::max(1, std::min(POOL_SIZE_(2) - 2, z_idx));
    };

    // if ( start_pt(0) > -1 && start_pt(0) < 0 )
    //     cout << "start_pt=" << start_pt.transpose() << " end_pt=" << end_pt.transpose() << endl;

    // 取出起点、终点对应的搜索节点
    GridNodePtr startPtr = GridNodeMap_[start_idx(0)][start_idx(1)][start_idx(2)];
    GridNodePtr endPtr = GridNodeMap_[end_idx(0)][end_idx(1)][end_idx(2)];

    // 用一个空队列把“待扩展队列”清空（比逐个弹出快得多）
    std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> empty;
    openSet_.swap(empty);

    GridNodePtr neighborPtr = NULL;
    GridNodePtr current = NULL;

    // 记录起终点的格子坐标
    endPtr->index = end_idx;

    startPtr->index = start_idx;
    // 起点：标记为“本轮已访问”，代价初始化为 0
    startPtr->rounds = rounds_;
    startPtr->gScore = 0;
    // 总代价估计 = 已走代价 + 到终点的估计距离
    startPtr->fScore = getHeu(startPtr, endPtr);
    // 状态设为“待扩展”；起点没有来路
    startPtr->state = GridNode::OPENSET; //put start node in open set
    startPtr->cameFrom = NULL;
    // 把起点放进待扩展队列，搜索正式开始
    openSet_.push(startPtr); //put start in open set

    double tentative_gScore;

    int num_iter = 0;
    // 【诊断】blocked_cnt：被障碍挡掉的邻居数；与 expanded 一起回答"为什么搜不到路"
    int blocked_cnt = 0;
    auto reportAstarFailure = [&](const char *why) {
      RCLCPP_WARN(logger_,
                  "[astar] event=search_failed reason=%s rid=%llu seg=%d expanded=%d blocked=%d(%.0f%%) "
                  "time=%.3fs pool=±%.2fm start=(%.2f,%.2f,%.2f) adj_s=%.2fm "
                  "end=(%.2f,%.2f,%.2f) adj_e=%.2fm",
                  why, static_cast<unsigned long long>(diag_rid_), diag_seg_,
                  num_iter, blocked_cnt,
                  num_iter > 0 ? 100.0 * blocked_cnt / num_iter : 0.0,
                  std::chrono::duration<double>(std::chrono::steady_clock::now() - time_1).count(),
                  POOL_SIZE_(0) * step_size_ * 0.5,
                  start_pt(0), start_pt(1), start_pt(2), last_start_adjust_,
                  end_pt(0), end_pt(1), end_pt(2), last_end_adjust_);
    };
    // 【verify-2039d24】æç´¢ç»ææ±æ»ï¼åªå¨æ¬æ¬¡æç´¢ççå½ä¸­è¿å¯è¾¾æ ¼æ¶ææã
    //   逐格明细只在 diag_verbose 下输出，避免日志膨胀。
    //   éæ¡ WARN ä¼è®©æ¥å¿è¨èå°ç¾ MB éçº§ã
    auto reportWouldDrop = [&]() {
      if (would_drop_this_search_ == 0)
        return;
      RCLCPP_WARN(logger_,
                  "[verify-2039d24] event=would_drop_summary rid=%llu seg=%d "
                  "cells=%llu expanded=%d blocked=%d old_would_drop=1",
                  static_cast<unsigned long long>(diag_rid_), diag_seg_,
                  static_cast<unsigned long long>(would_drop_this_search_),
                  num_iter, blocked_cnt);
    };
    // 主循环：只要还有待扩展的格子就继续
    while (!openSet_.empty())
    {
        // 迭代次数计数（仅用于统计）
        num_iter++;
        // 取出总代价估计最小的格子 —— 它最有希望通向终点
        current = openSet_.top();
        openSet_.pop();
        // 惰性删除：decrease-key 会重复入堆；旧条目可能已经 CLOSED 或属于上一轮。
        //   必须在终点判断之前跳过，否则一个陈旧的 endPtr 条目会被误判 SUCCESS。
        if (shouldSkipOpenSetEntry(*current, rounds_))
            continue;

        // if ( num_iter < 10000 )
        //     cout << "current=" << current->index.transpose() << endl;

        // 如果取出的正好是终点 → 搜索成功
        if (current->index(0) == endPtr->index(0) && current->index(1) == endPtr->index(1) && current->index(2) == endPtr->index(2))
        {
            // ros::Time time_2 = ros::Time::now();
            // printf("\033[34mA star iter:%d, time:%.3f\033[0m\n",num_iter, (time_2 - time_1).toSec()*1000);
            // if((time_2 - time_1).toSec() > 0.1)
            //     ROS_WARN("Time consume in A star path finding is %f", (time_2 - time_1).toSec() );
            // 顺着来路倒推出整条路径；如果 cameFrom 链异常，本次搜索按失败处理，
            // 不把半条/成环的路径交给优化器。
            vector<GridNodePtr> path;
            if (!retrievePath(current, path))
            {
                gridPath_.clear();
                reportWouldDrop();
                return ASTAR_RET::SEARCH_ERR;
            }
            gridPath_.swap(path);
            {
              double zmin = 1e9, zmax = -1e9;
              for (const auto &n : gridPath_)
              {
                const double zz = Index2Coord(n->index)(2);
                zmin = std::min(zmin, zz);
                zmax = std::max(zmax, zz);
              }
              if (zmax - zmin > 2.0 * step_size_)
                RCLCPP_INFO(logger_, "[astar-z] SUCCESS rid=%llu seg=%d path=%zu z=[%.2f,%.2f]",
                            static_cast<unsigned long long>(diag_rid_), diag_seg_, gridPath_.size(), zmin, zmax);
            }
            if (diag_verbose_)
              RCLCPP_INFO(logger_,
                          "[Astar] SUCCESS rid=%llu seg=%d expanded=%d blocked=%d time=%.3fs pool=±%.2fm path_pts=%zu",
                          static_cast<unsigned long long>(diag_rid_), diag_seg_, num_iter, blocked_cnt,
                          std::chrono::duration<double>(std::chrono::steady_clock::now() - time_1).count(),
                          POOL_SIZE_(0) * step_size_ * 0.5, gridPath_.size());
            // 返回成功
            reportWouldDrop();
            return ASTAR_RET::SUCCESS;
        }
        // 否则标记为“已扩展”，以后不再重复考虑
        current->state = GridNode::CLOSEDSET; //move current node from open set to closed set.

        // 只扩展 XY 8 邻域；z 由参考高度按 XY 查询，不提供 z 方向自由度。
        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
            {
                // 跳过“原地不动”的情况
                if (dx == 0 && dy == 0)
                    continue;

                Vector3i neighborIdx;
                neighborIdx(0) = (current->index)(0) + dx;
                neighborIdx(1) = (current->index)(1) + dy;
                neighborIdx(2) = heightIndexAtXY(neighborIdx(0), neighborIdx(1));

                // 越界检查（四周各留一圈，避免数组越界）
                if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 || neighborIdx(1) < 1 || neighborIdx(1) >= POOL_SIZE_(1) - 1 || neighborIdx(2) < 1 || neighborIdx(2) >= POOL_SIZE_(2) - 1)
                {
                    continue;
                }

                // 取出这个邻居对应的搜索节点
                neighborPtr = GridNodeMap_[neighborIdx(0)][neighborIdx(1)][neighborIdx(2)];
                neighborPtr->index = neighborIdx;

                // 判断这个邻居本轮是否已经被访问过
                bool flag_explored = neighborPtr->rounds == rounds_;

                // 已经扩展过 → 跳过，不用再算
                if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET)
                {
                    continue; //in closed set.
                }

                // 从当前格子走向邻居的方向，作为机器人的朝向
                const double neighbor_yaw = std::atan2(static_cast<double>(dy), static_cast<double>(dx));
                // 影子标记的线性索引：该 GridNode 在池中的唯一位置。
                //   neighborIdx 已在上面做过边界检查，可直接参与乘法。
                const int stamp_idx =
                    ((neighborIdx(0) * POOL_SIZE_(1)) + neighborIdx(1)) * POOL_SIZE_(2) + neighborIdx(2);
                const bool stamp_ok = stamp_idx >= 0 && stamp_idx < blocked_stamp_capacity_;
                const uint16_t round16 = static_cast<uint16_t>(rounds_ & 0xFFFF);

                // 邻居是障碍 → 走不通，跳过。
                //   【顺序很重要】障碍判定依赖朝向（getInflateOccupancy 只探
                //   pos ± offset·axis 两点，axis 随 yaw 旋转），因此同一格从
                //   不同方向接近，结论可能不同。**不能**在判定之前置 rounds：
                //   否则本方向被挡后，换个方向再来时 flag_explored 已为真，
                //   会落到"已发现"分支（只更新代价、不 push），该格永久丢失。
                if (checkOccupancy(Index2Coord(neighborPtr->index), neighbor_yaw))
                {
                    ++blocked_cnt;   // 【诊断】这个邻居被障碍挡掉了
                    // 【verify-2039d24】记下"本格本轮被挡过"。不改任何搜索行为。
                    if (stamp_ok) blocked_stamp_[stamp_idx] = round16;
                    continue;
                }

                // 【verify-2039d24】反事实观测：本格本轮先被挡、现在通过。
                //   这正是旧实现（在障碍判定前就置 rounds）会永久丢弃的可达格：
                //   旧版此时 flag_explored 已为真，会走"只更新代价、不 push"的
                //   分支，于是该格永远进不了 openSet_。
                //
                //   【必须排除"同方向重复"】同一格从**同一**方向被挡、再从同一
                //   方向通过是不可能的（yaw 相同 → getInflateOccupancy 结论相同），
                //   所以出现即说明是不同方向。但同一格从多个方向反复探测会重复
                //   计数，因此对"已计过的格子"只计一次（stamp 置为 round16^1 表示
                //   "本轮已计"），保证 would_drop_total_ 等于"受影响的格子数"而非
                //   "探测次数"。
                if (stamp_ok && blocked_stamp_[stamp_idx] == round16)
                {
                    ++would_drop_total_;
                    ++direction_dependent_;
                    ++would_drop_this_search_;
                    blocked_stamp_[stamp_idx] = static_cast<uint16_t>(round16 ^ 0x1);
                    // 逐格明细只在 diag_verbose 下打印：真实场景单次搜索可命中
                    //   上万格，逐条 WARN 会让日志膨胀到百 MB 量级（实测单次
                    //   运行 115 万条）。默认只保留搜索结束时的汇总计数。
                    if (diag_verbose_)
                        RCLCPP_INFO(logger_,
                                    "[verify-2039d24] event=would_drop rid=%llu seg=%d "
                                    "cell=(%d,%d,%d) from_dxdy=(%d,%d) yaw=%.0fdeg",
                                    static_cast<unsigned long long>(diag_rid_), diag_seg_,
                                    neighborIdx(0), neighborIdx(1), neighborIdx(2), dx, dy,
                                    neighbor_yaw * 180.0 / M_PI);
                }

                // 通过障碍检查后才标记“本轮访问过”，保证 rounds==rounds_ 蕴含
                //   “本格本轮确实通过过障碍检查并进入过分支”。
                neighborPtr->rounds = rounds_;

                // 三维欧氏距离 + z 变化惩罚 + 坡度平方惩罚
                //  dz 取当前节点与邻居节点（由参考高度查询得到的）实际格层差。
                const int dz_actual = neighborIdx(2) - (current->index)(2);
                const double static_cost =
                    std::sqrt(static_cast<double>(dx * dx + dy * dy + dz_actual * dz_actual)) +
                    kZStepWeight * std::abs(dz_actual) +
                    kSlopeWeight * (static_cast<double>(dz_actual * dz_actual) /
                                    static_cast<double>(dx * dx + dy * dy));
                // 试探性总代价 = 当前已走代价 + 这一步的代价
                tentative_gScore = current->gScore + static_cost;

                // 情况一：第一次发现这个邻居 → 记录来路和代价，放进队列
                if (!flag_explored)
                {
                    //discover a new node
                    neighborPtr->state = GridNode::OPENSET;
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    // 总代价估计 = 试探代价 + 到终点的估计距离
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                    openSet_.push(neighborPtr); //put neighbor in open set and record it.
                }
                // 情况二：以前来过，但这次走的更便宜 → 更新它的来路和代价
                else if (tentative_gScore < neighborPtr->gScore)
                { //in open set and need update
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                    openSet_.push(neighborPtr); // lazy decrease-key: duplicate entry
                }
            }
        // 每扩展完一轮都检查一次是否超时
        const auto time_2 = std::chrono::steady_clock::now();
        // 超过 0.2 秒还没搜完 → 放弃本次搜索
        if (std::chrono::duration<double>(time_2 - time_1).count() > 0.2)
        {
            reportAstarFailure("SEARCH_ERR(timeout 0.2s)");
            reportWouldDrop();
            return ASTAR_RET::SEARCH_ERR;
        }
    }

    // 队列都空了还没碰到终点 → 说明这条路根本走不通
    const auto time_2 = std::chrono::steady_clock::now();

    const double elapsed = std::chrono::duration<double>(time_2 - time_1).count();
    // 如果这次搜索特别慢（超过 0.1 秒），打一条警告方便排查
    if (elapsed > 0.1)
        RCLCPP_WARN(logger_,
                    "[astar] event=slow_search rid=%llu seg=%d elapsed=%.3fs iter=%d",
                    static_cast<unsigned long long>(diag_rid_), diag_seg_, elapsed, num_iter);

    // 【诊断 P12】"为什么搜不到路"——把搜索平面**真实看到**的东西打出来（每 5 秒最多一张）。
    //   与搜索完全一致：判定朝向 = 两端连线方向；每个 (x,y) 格的 z 按两端线性插值。
    //   图上：. 空   # 占据   o 出图   S 起点   E 终点
    {
      static double last_dump_s = -1e9;
      const double now_s =
          std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (now_s - last_dump_s > 5.0)
      {
        last_dump_s = now_s;
        const double diag_yaw = std::atan2(end_pt(1) - start_pt(1), end_pt(0) - start_pt(0));
        const Eigen::Vector2d s_xy = start_pt.head<2>(), e_xy = end_pt.head<2>();
        auto reference_z = [&](const Eigen::Vector2d &q) -> double {
          return referenceHeightAtXY(height_reference_, q);
        };
        int ring_occ = 0;
        for (int dy = -1; dy <= 1; ++dy)
          for (int dx = -1; dx <= 1; ++dx)
            if (dx != 0 || dy != 0)
            {
              Eigen::Vector3d q =
                  end_pt + Eigen::Vector3d(dx * step_size_, dy * step_size_, 0.0);
              q(2) = reference_z(q.head<2>());
              if (checkOccupancy(q, std::atan2(static_cast<double>(dy), static_cast<double>(dx))) != 0)
                ++ring_occ;
            }
        const int occ_s = checkOccupancy(Index2Coord(start_idx), diag_yaw);
        const int occ_e = checkOccupancy(Index2Coord(end_idx), diag_yaw);
        constexpr double CELL = 0.2;
        constexpr int NR = 12; // ±2.4 m
        // 【P13a】搜索"实际使用"的两端格子（经过脱困/推移之后）与原始点的差异
        const Eigen::Vector3d s_adj = Index2Coord(start_idx);
        const Eigen::Vector3d e_adj = Index2Coord(end_idx);
        const int occ_sa = checkOccupancy(s_adj, diag_yaw);
        const int occ_ea = checkOccupancy(e_adj, diag_yaw);
        auto exploredAt = [&](int ix, int iy, int iz) -> bool {
          if (ix < 0 || iy < 0 || iz < 0 || ix >= POOL_SIZE_(0) || iy >= POOL_SIZE_(1) || iz >= POOL_SIZE_(2))
            return false;
          return GridNodeMap_[ix][iy][iz]->rounds == rounds_;
        };
        int occ_ring_e_adj = 0, exp_ring3_e_adj = 0, exp_ring5_e_adj = 0;
        for (int dy = -2; dy <= 2; ++dy)
          for (int dx = -2; dx <= 2; ++dx)
          {
            if (dx == 0 && dy == 0)
              continue;
            if (std::abs(dx) <= 1 && std::abs(dy) <= 1)
            {
              const Eigen::Vector3d q = e_adj + Eigen::Vector3d(dx * step_size_, dy * step_size_, 0.0);
              if (checkOccupancy(q, std::atan2(static_cast<double>(dy), static_cast<double>(dx))) != 0)
                ++occ_ring_e_adj;
              if (exploredAt(end_idx(0) + dx, end_idx(1) + dy, end_idx(2)))
                ++exp_ring3_e_adj;
            }
            else if (exploredAt(end_idx(0) + dx, end_idx(1) + dy, end_idx(2)))
              ++exp_ring5_e_adj;
          }
        const bool map_verbose = diag_verbose_;
        if (map_verbose) {
          const Eigen::Vector3d mid = (s_adj + e_adj) / 2.0;
          RCLCPP_WARN(logger_,
                      "[Astar] 平面占用图① 原始: start=(%.2f,%.2f,%.2f) occ=%d | end=(%.2f,%.2f,%.2f) occ=%d | Δz=%.2fm | 原始E周围8格被占=%d/8",
                      start_pt(0), start_pt(1), start_pt(2), occ_s,
                      end_pt(0), end_pt(1), end_pt(2), occ_e,
                      end_pt(2) - start_pt(2), ring_occ);
          RCLCPP_WARN(logger_,
                      "[Astar] 平面占用图② 搜索实际用: Sa=(%.2f,%.2f,%.2f) occ=%d | Ea=(%.2f,%.2f,%.2f) occ=%d | 推移 Δs=%.2fm(%.2f,%.2f) Δe=%.2fm(%.2f,%.2f)",
                      s_adj(0), s_adj(1), s_adj(2), occ_sa,
                      e_adj(0), e_adj(1), e_adj(2), occ_ea,
                      last_start_adjust_, s_adj(0) - start_pt(0), s_adj(1) - start_pt(1),
                      last_end_adjust_, e_adj(0) - end_pt(0), e_adj(1) - end_pt(1));
          RCLCPP_WARN(logger_,
                      "[Astar] 平面占用图③ Ea 周围: 3x3被占=%d/8  3x3被搜索到=%d/8  5x5外圈被搜索到=%d/24 | expanded=%d blocked=%d pool=±%.2fm | 1格=0.20m .空 #占据 o出图 S/E=原始 s/e=搜索实际",
                      occ_ring_e_adj, exp_ring3_e_adj, exp_ring5_e_adj, num_iter, blocked_cnt,
                      POOL_SIZE_(0) * step_size_ * 0.5);
          std::string map;
          for (int iy = NR; iy >= -NR; --iy)
          {
            map += (iy % 3 == 0)
                       ? ("   " + std::string(iy < 0 ? "-" : "+") + std::to_string(std::abs(iy) * 20) + "cm ")
                       : std::string("       ");
            for (int ix = -NR; ix <= NR; ++ix)
            {
              Eigen::Vector3d q(mid(0) + ix * CELL, mid(1) + iy * CELL, 0.0);
              q(2) = reference_z(q.head<2>());
              const int o = checkOccupancy(q, diag_yaw);
              char c = (o < 0) ? 'o' : ((o > 0) ? '#' : '.');
              if ((q.head<2>() - s_xy).norm() < CELL * 0.5)
                c = 'S';
              if ((q.head<2>() - e_xy).norm() < CELL * 0.5)
                c = 'E';
              if ((q.head<2>() - s_adj.head<2>()).norm() < CELL * 0.5)
                c = 's';
              if ((q.head<2>() - e_adj.head<2>()).norm() < CELL * 0.5)
                c = 'e';
              map += c;
            }
            map += "\n";
          }
          RCLCPP_WARN(logger_, "%s", map.c_str());
        }
      }
    }

    reportAstarFailure("SEARCH_ERR(no path inside pool)");
    reportWouldDrop();
    // 返回“搜索失败”
    return ASTAR_RET::SEARCH_ERR;
}

// 固定起点、多目标的最短路搜索：用于 mode3 guide 的 odom→merge 连接。
// 只把参考路径上的候选点作为目标集合，起点绝不自动挪动。
// 使用目标集合的 XY 距离启发式，第一个被弹出的目标就是连接代价最小的 merge。
ASTAR_RET AStar::AstarSearchToGoalSet(const double step_size, Vector3d start_pt,
                                      const std::vector<Eigen::Vector3d> &goal_pts)
{
  const auto time_1 = std::chrono::steady_clock::now();
  ++rounds_;
  {
    std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> empty;
    openSet_.swap(empty);
  }
  gridPath_.clear();
  last_goal_index_ = -1;
  last_search_cost_ = 0.0;
  last_start_adjust_ = 0.0;
  last_end_adjust_ = 0.0;

  if (height_reference_.size() < 2 || goal_pts.empty())
  {
    RCLCPP_WARN(logger_, "[astar] event=goal_set_init_err reason=%s goals=%zu rid=%llu seg=%d",
                height_reference_.size() < 2 ? "missing_height_reference" : "empty_goals",
                goal_pts.size(), static_cast<unsigned long long>(diag_rid_), diag_seg_);
    return ASTAR_RET::INIT_ERR;
  }
  if (!start_pt.allFinite())
    return ASTAR_RET::INIT_ERR;

  // 搜索池中心取起点与全部目标的包围盒中心；候选点若超出搜索池会被跳过。
  Eigen::Vector3d mn = start_pt, mx = start_pt;
  bool any_goal = false;
  for (const auto &g : goal_pts)
  {
    if (!g.allFinite()) continue;
    mn = mn.cwiseMin(g);
    mx = mx.cwiseMax(g);
    any_goal = true;
  }
  if (!any_goal)
    return ASTAR_RET::INIT_ERR;
  center_ = 0.5 * (mn + mx);
  step_size_ = step_size;
  inv_step_size_ = 1.0 / step_size;

  auto in_pool = [&](const Eigen::Vector3i &idx) -> bool {
    return idx(0) >= 1 && idx(0) < POOL_SIZE_(0) - 1 &&
           idx(1) >= 1 && idx(1) < POOL_SIZE_(1) - 1 &&
           idx(2) >= 1 && idx(2) < POOL_SIZE_(2) - 1;
  };
  auto cell_key = [&](const Eigen::Vector3i &idx) -> int {
    return (idx(0) * POOL_SIZE_(1) + idx(1)) * POOL_SIZE_(2) + idx(2);
  };

  Eigen::Vector3i start_idx;
  if (!Coord2Index(start_pt, start_idx) || !in_pool(start_idx))
  {
    RCLCPP_WARN(logger_, "[astar] event=goal_set_init_err reason=start_out_of_pool rid=%llu seg=%d",
                static_cast<unsigned long long>(diag_rid_), diag_seg_);
    return ASTAR_RET::INIT_ERR;
  }

  auto heightIndexAtXY = [&](int x_idx, int y_idx) -> int {
    // 起点保留实际 z，避免把机器人当前高度替换成参考高度。
    if (x_idx == start_idx(0) && y_idx == start_idx(1))
      return start_idx(2);
    const Eigen::Vector3d sample =
        Index2Coord(Eigen::Vector3i(x_idx, y_idx, start_idx(2)));
    const double z = referenceHeightAtXY(height_reference_, sample.head<2>());
    const int z_idx =
        static_cast<int>(std::floor((z - center_(2)) * inv_step_size_ + 0.5)) + CENTER_IDX_(2);
    return std::max(1, std::min(POOL_SIZE_(2) - 2, z_idx));
  };

  // 目标集合：映射搜索格 -> 传入目标下标。一个格有多个参考样本时取第一个。
  std::unordered_map<int, int> goal_by_cell;
  std::vector<Eigen::Vector2d> goal_xy;
  goal_xy.reserve(goal_pts.size());
  int usable_goals = 0;
  for (int i = 0; i < static_cast<int>(goal_pts.size()); ++i)
  {
    const auto &g = goal_pts[i];
    if (!g.allFinite()) continue;
    Eigen::Vector3i idx;
    if (!Coord2Index(g, idx))
      continue;
    idx(2) = heightIndexAtXY(idx(0), idx(1));
    if (!in_pool(idx))
      continue;
    const int key = cell_key(idx);
    if (goal_by_cell.emplace(key, i).second)
    {
      ++usable_goals;
      goal_xy.emplace_back(g.x(), g.y());
    }
  }
  if (usable_goals == 0)
  {
    RCLCPP_WARN(logger_, "[astar] event=goal_set_init_err reason=no_goal_in_pool goals=%zu rid=%llu seg=%d",
                goal_pts.size(), static_cast<unsigned long long>(diag_rid_), diag_seg_);
    return ASTAR_RET::INIT_ERR;
  }

  constexpr double kZStepWeight = 0.5;
  constexpr double kSlopeWeight = 0.5;

  // 目标集合的 XY 距离下界，既 admissible 又 consistent：
  //   dist_to_set 是 1-Lipschitz；这里边代价不小于 XY 位移。
  // 用它可以明显加速多目标搜索，同时仍保证第一个弹出的目标就是最小连接代价。
  auto goal_xy_heuristic = [&](const Eigen::Vector3i &idx) -> double {
    const Eigen::Vector3d pos = Index2Coord(idx);
    double min_dist = std::numeric_limits<double>::infinity();
    for (const auto &g : goal_xy)
      min_dist = std::min(min_dist, std::hypot(pos.x() - g.x(), pos.y() - g.y()));
    min_dist /= step_size_;
    return std::isfinite(min_dist) ? min_dist : 0.0;
  };

  GridNodePtr startPtr = GridNodeMap_[start_idx(0)][start_idx(1)][start_idx(2)];
  startPtr->index = start_idx;
  startPtr->rounds = rounds_;
  startPtr->gScore = 0.0;
  startPtr->fScore = goal_xy_heuristic(start_idx);
  startPtr->state = GridNode::OPENSET;
  startPtr->cameFrom = NULL;
  openSet_.push(startPtr);

  while (!openSet_.empty())
  {
    GridNodePtr current = openSet_.top();
    openSet_.pop();
    if (shouldSkipOpenSetEntry(*current, rounds_))
      continue;

    const auto goal_it = goal_by_cell.find(cell_key(current->index));
    if (goal_it != goal_by_cell.end())
    {
      vector<GridNodePtr> path;
      if (!retrievePath(current, path))
      {
        gridPath_.clear();
        return ASTAR_RET::SEARCH_ERR;
      }
      gridPath_.swap(path);
      last_goal_index_ = goal_it->second;
      last_search_cost_ = current->gScore;
      return ASTAR_RET::SUCCESS;
    }

    current->state = GridNode::CLOSEDSET;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
      {
        if (dx == 0 && dy == 0)
          continue;
        Eigen::Vector3i neighborIdx;
        neighborIdx(0) = current->index(0) + dx;
        neighborIdx(1) = current->index(1) + dy;
        neighborIdx(2) = heightIndexAtXY(neighborIdx(0), neighborIdx(1));
        if (!in_pool(neighborIdx))
          continue;

        GridNodePtr neighborPtr = GridNodeMap_[neighborIdx(0)][neighborIdx(1)][neighborIdx(2)];
        neighborPtr->index = neighborIdx;
        const bool flag_explored = neighborPtr->rounds == rounds_;
        if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET)
          continue;

        const double yaw = std::atan2(static_cast<double>(dy), static_cast<double>(dx));
        if (checkOccupancy(Index2Coord(neighborPtr->index), yaw))
          continue;
        neighborPtr->rounds = rounds_;

        const int dz_actual = neighborIdx(2) - current->index(2);
        const double static_cost =
            std::sqrt(static_cast<double>(dx * dx + dy * dy + dz_actual * dz_actual)) +
            kZStepWeight * std::abs(dz_actual) +
            kSlopeWeight * (static_cast<double>(dz_actual * dz_actual) /
                            static_cast<double>(dx * dx + dy * dy));
        const double tentative_gScore = current->gScore + static_cost;
        if (!flag_explored)
        {
          neighborPtr->state = GridNode::OPENSET;
          neighborPtr->cameFrom = current;
          neighborPtr->gScore = tentative_gScore;
          neighborPtr->fScore = tentative_gScore + goal_xy_heuristic(neighborPtr->index);
          openSet_.push(neighborPtr);
        }
        else if (tentative_gScore < neighborPtr->gScore)
        {
          neighborPtr->cameFrom = current;
          neighborPtr->gScore = tentative_gScore;
          neighborPtr->fScore = tentative_gScore + goal_xy_heuristic(neighborPtr->index);
          openSet_.push(neighborPtr);
        }
      }

    const auto time_2 = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(time_2 - time_1).count() > 0.2)
      return ASTAR_RET::SEARCH_ERR;
  }

  gridPath_.clear();
  return ASTAR_RET::SEARCH_ERR;
}

// 把刚才搜到的格子路径换算成世界坐标，并反转成“起点→终点”的顺序返回。
vector<Vector3d> AStar::getPath()
{
    vector<Vector3d> path;

    // 把格子路径里每个节点换算成世界坐标
    for (auto ptr : gridPath_)
        path.push_back(Index2Coord(ptr->index));

    // 翻转顺序：从“终点→起点”变成“起点→终点”
    reverse(path.begin(), path.end());
    return path;
}
