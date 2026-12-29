// ============================================================================
// 文件：include/path_searching/dyn_a_star.h
//
// 【这个文件是干什么的】
//   定义 A*（读作 A-star）寻路算法。A* 是最经典的“找一条最短通路”算法。
//   它在一张网格地图上，从起点一步步往外扩散，直到找到终点。
//
// 【在本项目里的角色】
//   它不负责生成最终轨迹，只负责“告诉 B 样条优化器往哪边绕开障碍”。
//   当轨迹中间有一段撞上障碍时，就用 A* 在这段的两端之间找一条绕行路线，
//   然后用这条路线去“顶开”B 样条的控制点。
//
// 【注意】虽然文件名叫 dyn_a_star（dynamic），但实现其实是普通的网格 A*，
//   没有速度/加速度状态，输出的是纯位置点列。
//
// 【建议阅读顺序】
//   先看 GridNode（搜索节点）→ 再看 AStar 类 → 最后看 dyn_a_star.cpp 的 AstarSearch
// ============================================================================
#ifndef _DYN_A_STAR_H_
#define _DYN_A_STAR_H_

#include <iostream>
#include <cstdint>
#include <cmath>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>
#include <plan_env/grid_map.h>
#include <queue>

// 【哨兵值】grid 节点 gScore/fScore 的“未赋值”初值。
//   原写法 `1 >> 20` 是整数右移，结果恒为 0（不是 2^20），令默认代价等于
//   最小值——任何依赖“代价 >= inf 表示未访问”的判断都会失效。
//   这里改成 1e9：远大于真实代价（搜索池满打满算 100×100×100 格，
//   单步 ≤ √3，总代价 < 3e4），语义上等价于“无穷”，且不会像
//   std::numeric_limits<double>::infinity() 那样在 inf-inf 时产生 NaN。
//
//   注意：**不要**用 gScore == inf 判断“本轮未访问”。GridNode 在
//   initGridMap 时一次性创建、全程复用，本初值只在 new 时生效一次；
//   “本轮是否访问过”由 rounds 机制负责（见 dyn_a_star.cpp AstarSearch）。
constexpr double inf = 1e9;
struct GridNode;
typedef GridNode *GridNodePtr;

// A* 的返回值：SUCCESS=成功找到路径，INIT_ERR=起点/终点有问题，SEARCH_ERR=没搜到。
enum ASTAR_RET
{
	SUCCESS,
	INIT_ERR,
	SEARCH_ERR
};

// 搜索用的“格子节点”：网格上的每一个格子，在搜索时就是一个 GridNode。
//   index    这个格子的整数坐标 (x,y,z)
//   gScore   从起点走到这里的实际花费
//   fScore   预估总花费 = gScore + 到终点的估计距离（用来决定先扩展谁）
//   cameFrom 我是从哪个格子走过来的（用于最后倒推出整条路径）
struct GridNode
{
	enum enum_state
	{
		OPENSET = 1,
		CLOSEDSET = 2,
		UNDEFINED = 3
	};

// 每调用一次搜索就递增，用来区分“这一次搜索”和“上一次搜索”，
// 避免每次搜索都把所有节点重置一遍（省时间的小技巧）。
	int rounds{0}; // Distinguish every call
	enum enum_state state
	{
		UNDEFINED
	};
// 这个格子在网格里的整数坐标
	Eigen::Vector3i index;

	double gScore{inf}, fScore{inf};
	GridNodePtr cameFrom{NULL};
};

// 惰性删除：堆里可能同时存在同一节点的旧条目（decrease-key 时重复入堆）。
//   弹出时跳过“上一轮/已经 CLOSED”的条目，避免把旧路径当成当前最优节点。
inline bool shouldSkipOpenSetEntry(const GridNode &node, int current_rounds)
{
	return node.rounds != current_rounds || node.state == GridNode::CLOSEDSET;
}

// 世界坐标 → 最近的整数格子偏移（相对搜索中心）。
//   必须用 floor(x+0.5)，不能 static_cast<int>：后者对负数向零截断，
//   会让负半轴的格子偏一格，与 Index2Coord 不再互逆。
inline Eigen::Vector3i coordToNearestIndex(const Eigen::Vector3d &pt,
                                           const Eigen::Vector3d &center,
                                           double inv_step_size)
{
	return ((pt - center) * inv_step_size + Eigen::Vector3d(0.5, 0.5, 0.5))
	    .array()
	    .floor()
	    .cast<int>();
}

// 优先队列的比较器：让 fScore 小的节点排在前面（先被取出、先被扩展）。
class NodeComparator
{
public:
	bool operator()(GridNodePtr node1, GridNodePtr node2)
	{
		return node1->fScore > node2->fScore;
	}
};

// A* 算法本体。
class AStar
{
private:
	GridMap::Ptr grid_map_;

	inline void coord2gridIndexFast(const double x, const double y, const double z, int &id_x, int &id_y, int &id_z);

// 三种“到终点的估计距离”写法。实际只用 getDiagHeu（对角距离），另两个没用上。
	double getDiagHeu(GridNodePtr node1, GridNodePtr node2);
	double getManhHeu(GridNodePtr node1, GridNodePtr node2);
	double getEuclHeu(GridNodePtr node1, GridNodePtr node2);
	inline double getHeu(GridNodePtr node1, GridNodePtr node2);

	bool ConvertToIndexAndAdjustStartEndPoints(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt, Eigen::Vector3i &start_idx, Eigen::Vector3i &end_idx);

	inline Eigen::Vector3d Index2Coord(const Eigen::Vector3i &index) const;
	inline bool Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const;

	//bool (*checkOccupancyPtr)( const Eigen::Vector3d &pos );

	inline int checkOccupancy(const Eigen::Vector3d &pos, const double yaw) { return grid_map_->getInflateOccupancy(pos, yaw); }

	bool retrievePath(GridNodePtr current, std::vector<GridNodePtr> &path);

	double step_size_, inv_step_size_;
	Eigen::Vector3d center_;
	Eigen::Vector3i CENTER_IDX_, POOL_SIZE_;
	// 【诊断】上一次搜索中，起点/终点因落在障碍里被挪动的距离(m)，0=没挪
	double last_start_adjust_{0.0}, last_end_adjust_{0.0};
	// 最近一次“固定起点、多目标”搜索选中的目标下标与连接代价。
	int last_goal_index_{-1};
	double last_search_cost_{0.0};
	uint64_t diag_rid_{0};
	int diag_seg_{-1};
	bool diag_verbose_{false};
	// 世界系参考折线；A* 节点的 z 按 XY 从这条折线查询。每个规划周期由 planner_manager 刷新。
	// 只影响 A* 搜索/碰撞查询，不改变最终 B 样条轨迹的 z。
	std::vector<Eigen::Vector3d> height_reference_;
	ASTAR_RET runSearch(const double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt);
	rclcpp::Logger logger_{rclcpp::get_logger("path_searching")};
	const double tie_breaker_ = 1.0 + 1.0 / 10000;

	std::vector<GridNodePtr> gridPath_;

	GridNodePtr ***GridNodeMap_;
	std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> openSet_;

	int rounds_{0};

	// 【verify-2039d24】反事实观测用的"影子标记"。
	//   记录"本格本轮曾从某个方向被障碍挡住"，与 rounds（表示"本轮已通过
	//   障碍检查"）是两个独立语义。若某格先被挡、后又被通过，那就是旧实现
	//   会永久丢弃的可达格 —— 这里据实计数，不改任何搜索行为。
	//   用扁平 uint16 数组而不是 unordered_set：当前搜索池 100 万格，blocked
	//   可达数千次/轮，哈希分配开销不可接受；数组按"指针线性索引 + 轮次低
	//   16 位"判重，O(1) 且无内存分配（每 65536 轮才需回绕风险，实际进程
	//   寿命内不可能达到）。
	std::vector<uint16_t> blocked_stamp_;
	int32_t blocked_stamp_capacity_{0};
	uint64_t would_drop_total_{0};   // 本进程累计"旧实现会丢弃"的格子次数
	uint64_t would_drop_this_search_{0}; // 本次 AstarSearch 内的计数，结束时报一条汇总
	uint64_t direction_dependent_{0}; // 同格不同方向结论不同（真正触发前提）的次数

	void ensureBlockedStampCapacity(int n);

public:
	typedef std::shared_ptr<AStar> Ptr;

	AStar(){};
	~AStar();

// 初始化：关联地图，并分配一块 pool_size 大小的搜索空间（由 planner_manager 传入，当前为 100x100x100 格）。
	void initGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size);

// 【核心】开始搜索。step_size 是格子边长（这里直接用地图像素分辨率），
// start_pt / end_pt 是世界坐标里的起点和终点。
// 只扩展 XY 8 邻域；除起终点外，节点 z 由 height_reference_ 查询。
	ASTAR_RET AstarSearch(const double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt);
	// 规划期起点连接：起点固定，目标集合是全局参考路径上的候选 merge。
	// 返回连接代价最小的目标；起点不自动脱困，候选目标也不自动脱困。
	ASTAR_RET AstarSearchToGoalSet(const double step_size, Eigen::Vector3d start_pt,
	                               const std::vector<Eigen::Vector3d> &goal_pts);
	void setHeightReference(const std::vector<Eigen::Vector3d> &path) { height_reference_ = path; }
	void clearHeightReference() { height_reference_.clear(); }
	const std::vector<Eigen::Vector3d> &heightReference() const { return height_reference_; }

	void setDiagContext(uint64_t rid, int seg, bool verbose) { diag_rid_ = rid; diag_seg_ = seg; diag_verbose_ = verbose; }
	void setLogger(const rclcpp::Logger &logger) { logger_ = logger; }
	double getLastStartAdjust() const { return last_start_adjust_; }
	double getLastEndAdjust() const { return last_end_adjust_; }
	double getLastSearchCost() const { return last_search_cost_; }
	int getLastGoalIndex() const { return last_goal_index_; }

// 取出上一步搜到的路径（一串世界坐标点，从起点排到终点）。
	std::vector<Eigen::Vector3d> getPath();
};

inline double AStar::getHeu(GridNodePtr node1, GridNodePtr node2)
{
	return tie_breaker_ * getDiagHeu(node1, node2);
}

inline Eigen::Vector3d AStar::Index2Coord(const Eigen::Vector3i &index) const
{
	return ((index - CENTER_IDX_).cast<double>() * step_size_) + center_;
};

inline bool AStar::Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const
{
	idx = coordToNearestIndex(pt, center_, inv_step_size_) + CENTER_IDX_;

	if (idx(0) < 0 || idx(0) >= POOL_SIZE_(0) || idx(1) < 0 || idx(1) >= POOL_SIZE_(1) || idx(2) < 0 || idx(2) >= POOL_SIZE_(2))
	{
		// 出搜索池是搜索/脱困控制流的一部分，由 AstarSearch 统一按 INIT_ERR 上报；
		// 这里不逐次打印，避免脱困时每个候选点刷一条 ERROR。
		return false;
	}

	return true;
};

#endif
