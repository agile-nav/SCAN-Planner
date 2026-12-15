// ============================================================================
// 文件：src/grid_map.cpp —— 栅格地图的实现（本项目最“底层”的文件）
//
// 【一句话说明白它在干嘛】
//   把传感器每次扫到的数据，变成一张“哪里是障碍”的 3D 小方块地图；
//   并对外提供“这个位置能不能站”的查询。
//
// 【地图更新的三步曲】（第 743 行的 updateOccupancyCallback 是入口）
//   1. projectDepthImage()：深度图 → 一堆 3D 点（激光模式跳过这步）
//   2. raycastProcess()   ：从传感器出发，沿每条光束走格子，标记“命中/空闲”
//   3. applyOccupancyUpdate()：把标记累积成概率，跨过门槛就算障碍（并更新膨胀）
//
// 【建议阅读顺序】
//   initMap → updateOccupancyCallback → raycastProcess → getInflateOccupancy(在 .h)
// ============================================================================
#include "plan_env/grid_map.h"
#include "plan_env/depth_projection_utils.h"
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>
#include <stdexcept>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace
{
template <typename T>
// 小工具：读一个参数。若参数未声明则先声明（用默认值），再把值取到 value。
void load_parameter(rclcpp::Node *node, const std::string &name, T &value, const T &default_value)
{
  if (!node->has_parameter(name))
    node->declare_parameter<T>(name, default_value);
  node->get_parameter(name, value);
}

// 判断射线段 start→end 是否与地图盒子相交。
//   用于 cloudCallback 的“局部范围外点”过滤：
//   - 传感器在地图内时，指向地图内的射线会返回 true；
//   - 传感器在地图外时，只有真正穿过盒子的方向才返回 true；
//   - 只在起点处擦到盒子（tmax≈0）不算，避免保留无效点。
bool raySegmentIntersectsBox(const Eigen::Vector3d &start, const Eigen::Vector3d &end,
                             const Eigen::Vector3d &box_min, const Eigen::Vector3d &box_max)
{
  const Eigen::Vector3d d = end - start;
  double tmin = 0.0;
  double tmax = 1.0;
  for (int i = 0; i < 3; ++i)
  {
    if (std::fabs(d(i)) < 1e-12)
    {
      if (start(i) < box_min(i) || start(i) > box_max(i))
        return false;
      continue;
    }
    double t1 = (box_min(i) - start(i)) / d(i);
    double t2 = (box_max(i) - start(i)) / d(i);
    if (t1 > t2)
      std::swap(t1, t2);
    tmin = std::max(tmin, t1);
    tmax = std::min(tmax, t2);
    if (tmin > tmax)
      return false;
  }
  return tmax > 0.0 && tmin <= 1.0;
}
}  // namespace

// ==========================================================================
// initMap：整个地图的初始化，只执行一次。
//   1. 读取全部参数（分辨率、地图尺寸、概率、膨胀、相机内参……）
//   2. 把概率换算成 log-odds，并算好各种边界/索引
//   3. 分配三块核心缓冲区（占据概率、膨胀标志、膨胀计数）
//   4. 订阅话题：深度图+位姿 或 点云+位姿；另订阅 body_pose 用于滑动地图
//   5. 创建两个 50ms 定时器（更新地图 / 发布可视化）
//   6. 创建发布器（占据点云、膨胀点云、地图盒子、未知区域……）
// ==========================================================================
void GridMap::initMap(rclcpp::Node *node)
{
  // 记住节点指针（读参数、发日志、建话题都要用）
  node_ = node;
  logger_ = node->get_logger();

  /* get parameter */
  // 下面这一大段：从 YAML 把所有参数读进 mp_（参数结构体）
  double x_size, y_size, z_size;
  // 分辨率、地图在三个方向上的尺寸
  load_parameter(node_, "grid_map.resolution", mp_.resolution_, -1.0);
  load_parameter(node_, "grid_map.sliding_map_size_x", x_size, -1.0);
  load_parameter(node_, "grid_map.sliding_map_size_y", y_size, -1.0);
  load_parameter(node_, "grid_map.sliding_map_size_z", z_size, -1.0);
  // 局部更新范围：只处理传感器周围这一块，默认取地图尺寸的一半
  load_parameter(node_, "grid_map.local_update_range_x", mp_.local_update_range_(0), x_size / 2.0);
  load_parameter(node_, "grid_map.local_update_range_y", mp_.local_update_range_(1), y_size / 2.0);
  load_parameter(node_, "grid_map.local_update_range_z", mp_.local_update_range_(2), z_size / 2.0);
  
  // 障碍膨胀的上下范围，以及机器人“双圆柱”的半径与偏移
  load_parameter(node_, "grid_map.obstacles_inflation_z_up", mp_.obstacles_inflation_z_up, -1.0);
  load_parameter(node_, "grid_map.obstacles_inflation_z_down", mp_.obstacles_inflation_z_down, -1.0);
  load_parameter(node_, "grid_map.double_cylinder_radius", mp_.double_cylinder_radius_, -1.0);
  load_parameter(node_, "grid_map.double_cylinder_offset", mp_.double_cylinder_offset_, 0.0);
  load_parameter(node_, "grid_map.tilt_collision_enable", mp_.tilt_collision_enable_, true);
  // 【P11 自过滤】传感器周围 self_filter_radius 球内的点不写入地图；<=0 = 关闭
  load_parameter(node_, "grid_map.self_filter_radius", mp_.self_filter_radius_, 0.0);
  RCLCPP_INFO(logger_, "[GridMap] self_filter_radius = %.2f m (<=0 关闭)", mp_.self_filter_radius_);
  load_parameter(node_, "grid_map.map_sliding_en", mp_.map_sliding_en_, true);
  load_parameter(node_, "grid_map.map_sliding_thresh", mp_.map_sliding_thresh_, mp_.resolution_);

  // 深度相机内参 fx / fy / cx / cy
  load_parameter(node_, "grid_map.fx", mp_.fx_, -1.0);
  load_parameter(node_, "grid_map.fy", mp_.fy_, -1.0);
  load_parameter(node_, "grid_map.cx", mp_.cx_, -1.0);
  load_parameter(node_, "grid_map.cy", mp_.cy_, -1.0);

  // 深度图过滤参数：太近忽略、太远视为无遮挡、每隔几像素取一个点
  load_parameter(node_, "grid_map.depth_filter_maxdist", mp_.depth_filter_maxdist_, -1.0);
  load_parameter(node_, "grid_map.depth_filter_mindist", mp_.depth_filter_mindist_, -1.0);
  load_parameter(node_, "grid_map.depth_filter_margin", mp_.depth_filter_margin_, -1);
  load_parameter(node_, "grid_map.k_depth_scaling_factor", mp_.k_depth_scaling_factor_, -1.0);
  load_parameter(node_, "grid_map.skip_pixel", mp_.skip_pixel_, -1);
  // 0 会让下面的投影循环步长变成 0（死循环），也会让容量计算除零。
  //   配置非法时退化为逐像素，至少保证状态机不会卡死。
  if (mp_.skip_pixel_ < 1)
  {
    RCLCPP_WARN(logger_, "[GridMap] grid_map.skip_pixel=%d is invalid; clamped to 1",
                mp_.skip_pixel_);
    mp_.skip_pixel_ = 1;
  }

  // 占据概率模型的五个参数，以及单条射线的最大长度
  load_parameter(node_, "grid_map.p_hit", mp_.p_hit_, -1.0);
  load_parameter(node_, "grid_map.p_miss", mp_.p_miss_, -1.0);
  load_parameter(node_, "grid_map.p_min", mp_.p_min_, -1.0);
  load_parameter(node_, "grid_map.p_max", mp_.p_max_, -1.0);
  load_parameter(node_, "grid_map.p_occ", mp_.p_occ_, -1.0);
  load_parameter(node_, "grid_map.max_ray_length", mp_.max_ray_length_, -0.1);

  // 可视化高度（超过它的障碍不显示）、是否打印耗时
  load_parameter(node_, "grid_map.vis_height", mp_.vis_height_, 0.3);
  load_parameter(node_, "grid_map.show_occ_time", mp_.show_occ_time_, false);
  // 发布给 RViz / 外部前端的显示降采样。只影响两个地图点云话题，
  //   不改变 resolution / 膨胀层 / A* / 碰撞检测。
  load_parameter(node_, "grid_map.publish_voxel_size", mp_.publish_voxel_size_, 0.0);
  if (!std::isfinite(mp_.publish_voxel_size_) || mp_.publish_voxel_size_ < 0.0)
  {
    RCLCPP_WARN(logger_,
                "[GridMap] grid_map.publish_voxel_size=%.3f is invalid; disabling downsample",
                mp_.publish_voxel_size_);
    mp_.publish_voxel_size_ = 0.0;
  }
  load_parameter(node_, "grid_map.publish_surface_only", mp_.publish_surface_only_, false);
  load_parameter(node_, "grid_map.publish_rate", mp_.publish_rate_, 20.0);
  if (!std::isfinite(mp_.publish_rate_) || mp_.publish_rate_ <= 0.0)
  {
    RCLCPP_WARN(logger_,
                "[GridMap] grid_map.publish_rate=%.3f is invalid; falling back to 20Hz",
                mp_.publish_rate_);
    mp_.publish_rate_ = 20.0;
  }
  const double publish_rate_hz = std::clamp(mp_.publish_rate_, 1.0, 50.0);
  const int publish_period_ms =
      std::max(1, static_cast<int>(std::lround(1000.0 / publish_rate_hz)));
  const int publish_stride =
      scan_planner::publishVoxelStride(mp_.resolution_, mp_.publish_voxel_size_);
  RCLCPP_INFO(logger_,
              "[GridMap] publish cloud: requested_voxel=%.2fm stride=%d actual_voxel=%.2fm "
              "surface_only=%d rate=%.1fHz",
              mp_.publish_voxel_size_, publish_stride,
              publish_stride * mp_.resolution_, static_cast<int>(mp_.publish_surface_only_),
              publish_rate_hz);

  // 坐标框架名、滑动地图框架名、地面高度
  load_parameter(node_, "grid_map.frame_id", mp_.frame_id_, string("world"));
  load_parameter(node_, "grid_map.sliding_map_frame_id", mp_.sliding_map_frame_id_, string("sliding_map"));
  load_parameter(node_, "grid_map.ground_height", mp_.ground_height_, 0.0);

  // 传感器类型、点云是否已是世界系、是否需要外参
  load_parameter(node_, "grid_map.sensor_type", mp_.sensor_type_, string("lidar"));
  load_parameter(node_, "grid_map.cloud_is_world", mp_.cloud_is_world_, true);
  load_parameter(node_, "grid_map.need_extrinsic", mp_.need_extrinsic_, true);

  // 激光与相机的外参：xyz(米) + rpy(弧度)，默认值与原先硬编码值完全一致。
  // 机型档案里可以用 grid_map.lidar_extrinsic_* / depth_extrinsic_* 覆盖。
  auto make_extrinsic = [](const std::vector<double> &xyz, const std::vector<double> &rpy) {
    Eigen::AngleAxisd roll(rpy[0], Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd pitch(rpy[1], Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd yaw(rpy[2], Eigen::Vector3d::UnitZ());
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = (yaw * pitch * roll).toRotationMatrix();
    T.block<3, 1>(0, 3) = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    return T;
  };
  std::vector<double> lidar_xyz, lidar_rpy, depth_xyz, depth_rpy;
  load_parameter(node_, "grid_map.lidar_extrinsic_xyz", lidar_xyz,
                 std::vector<double>{-0.011, -0.02329, 0.04412});
  load_parameter(node_, "grid_map.lidar_extrinsic_rpy", lidar_rpy,
                 std::vector<double>{0.0, 0.0, 0.0});
  load_parameter(node_, "grid_map.depth_extrinsic_xyz", depth_xyz,
                 std::vector<double>{-0.1517, 0.0, 0.0751});
  load_parameter(node_, "grid_map.depth_extrinsic_rpy", depth_rpy,
                 std::vector<double>{-M_PI / 4.0, 0.0, -M_PI / 2.0});
  if (lidar_xyz.size() != 3 || lidar_rpy.size() != 3 ||
      depth_xyz.size() != 3 || depth_rpy.size() != 3)
    throw std::runtime_error("grid_map.*_extrinsic_{xyz,rpy} must be 3-element arrays");
  mp_.lidar_extrinsic_ = make_extrinsic(lidar_xyz, lidar_rpy);
  mp_.depth_extrinsic_ = make_extrinsic(depth_xyz, depth_rpy);
      
  // 传感器类型只允许 lidar / depth，写错了就回退成 lidar
  if (mp_.sensor_type_ != "lidar" && mp_.sensor_type_ != "depth")
  {
    RCLCPP_ERROR(logger_, "[GridMap] invalid grid_map.sensor_type: %s; falling back to lidar",
                 mp_.sensor_type_.c_str());
    mp_.sensor_type_ = "lidar";
  }

  // 分辨率的倒数（坐标与格子编号互转时用乘法更快）
  mp_.resolution_inv_ = 1 / mp_.resolution_;
  // 地图原点：让地图在水平方向以原点为中心，竖直方向从地面高度开始
  mp_.map_origin_ = Eigen::Vector3d(-x_size / 2.0, -y_size / 2.0, mp_.ground_height_);
  mp_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

  // 把概率换算成 log-odds（对数几率）：这样“多次观测累加”就直接做加法
  mp_.prob_hit_log_ = logit(mp_.p_hit_);
  mp_.prob_miss_log_ = logit(mp_.p_miss_);
  mp_.clamp_min_log_ = logit(mp_.p_min_);
  mp_.clamp_max_log_ = logit(mp_.p_max_);
  mp_.min_occupancy_log_ = logit(mp_.p_occ_);
  // 用一个“比下限再低一点点”的值表示“这一格还没被观测过”
  mp_.unknown_flag_ = 0.01;
  // 滑动阈值换算成格子数（至少 1 格）
  mp_.map_sliding_thresh_vox_ = std::max(1, static_cast<int>(std::ceil(mp_.map_sliding_thresh_ * mp_.resolution_inv_)));

  // 打印概率模型参数（打印概率本身，便于与 YAML 对照）
  RCLCPP_INFO(logger_,
              "[map] event=init p_hit=%.2f p_miss=%.2f p_min=%.2f p_max=%.2f p_occ=%.2f",
              mp_.p_hit_, mp_.p_miss_, mp_.p_min_, mp_.p_max_, mp_.p_occ_);

  // 各个方向的格子总数 = 地图尺寸 ÷ 分辨率
  for (int i = 0; i < 3; ++i)
    mp_.map_voxel_num_(i) = ceil(mp_.map_size_(i) / mp_.resolution_);

  // 地图边界的上下限（世界坐标），以及对应的格子编号
  mp_.map_min_boundary_ = mp_.map_origin_;
  mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;
  // 顺便记下“中心格子”的编号（滑动地图以它为中心）
  posToIndex(mp_.map_origin_, mp_.map_bound_min_idx_);
  mp_.map_bound_max_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ - Eigen::Vector3i::Ones();
  mp_.map_origin_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ / 2;
  // 由中心格子反算边界，保证前后一致
  updateMapBoundaryFromIndex();

  // initialize data buffers

  // 缓冲区大小 = 三个方向格子数的乘积（整张地图存在一块连续内存里）
  int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);

  // 三块核心缓冲区：占据概率、膨胀标志、膨胀计数
  md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.clamp_min_log_ - mp_.unknown_flag_);
  md_.occupancy_buffer_inflate_ = vector<char>(buffer_size, 0);
  md_.occupancy_buffer_inflate_cnt_ = vector<int>(buffer_size, 0);
  rebuildInflationOffsets();

  // 光线遍历用的临时计数与标记（每帧会复位）
  md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
  md_.count_hit_ = vector<short>(buffer_size, 0);
  md_.flag_rayend_ = vector<uint8_t>(buffer_size, 0);
  md_.flag_traverse_ = vector<uint8_t>(buffer_size, 0);
  md_.touched_voxels_.clear();

  // 预分配“投影点”数组（按 640×480 深度图、隔 skip_pixel 取点来估算容量）
  md_.proj_points_.resize(scan_planner::depthProjectionCapacity(640, 480, mp_.skip_pixel_));
  md_.proj_points_cnt = 0;

  /* init callback */
  // 准备 TF 广播器（用于发布 world→sliding_map）
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*node_);

  // 深度模式：用 message_filters 把“深度图”和“传感器位姿”按时间戳配对
  if (mp_.sensor_type_ == "depth")
  {
    depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>();
    depth_pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>();
    depth_sub_->subscribe(node_, "depth", rmw_qos_profile_sensor_data);
    depth_pose_sub_->subscribe(node_, "sensor_pose", rmw_qos_profile_sensor_data);

    // 时间同步器：只有两路消息时间足够接近时，才触发一次回调
    sync_image_pose_.reset(new message_filters::Synchronizer<SyncPolicyImagePose>(
        SyncPolicyImagePose(100), *depth_sub_, *depth_pose_sub_));
    sync_image_pose_->registerCallback(
        std::bind(&GridMap::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
  }
  // 激光模式：分别订阅“传感器位姿”和“点云”两路话题
  else if (mp_.sensor_type_ == "lidar")
  {
    lidar_pose_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "sensor_pose", rclcpp::SensorDataQoS(),
        std::bind(&GridMap::sensorPoseCallback, this, std::placeholders::_1));
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "cloud", rclcpp::SensorDataQoS(),
        std::bind(&GridMap::cloudCallback, this, std::placeholders::_1));
  }

  // 两种模式都要订阅 body_pose，用于让滑动地图跟随机器人
  sliding_map_frame_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "body_pose", rclcpp::SensorDataQoS(),
      std::bind(&GridMap::slidingMapFrameCallback, this, std::placeholders::_1));

  // 50ms 定时器：融合传感器数据、更新地图
  occ_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                        std::bind(&GridMap::updateOccupancyCallback, this));
  // 50ms 定时器：保持原有可视化行为：占据/膨胀/bbox/TF/深度点云。
  vis_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                        std::bind(&GridMap::visCallback, this));
  // 新话题：降采样后的膨胀点云，单独按 publish_rate 发布。
  cloud_timer_ = node_->create_wall_timer(std::chrono::milliseconds(publish_period_ms),
                                          [this]() { publishInflateDownsampled(); });

  // 发布器：占据点云、膨胀点云、地图盒子
  map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy", rclcpp::SensorDataQoS());
  map_inf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy_inflate", rclcpp::SensorDataQoS());
  // 降采样膨胀点云（新话题）；原 /grid_map/occupancy_inflate 继续发全分辨率。
  map_inf_downsampled_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "grid_map/occupancy_inflate_downsampled", rclcpp::SensorDataQoS());
  sliding_map_bbox_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("grid_map/sliding_map_bbox", 10);

  // 发布器：未知区域点云、深度投影点云、传感器外参位姿
  unknown_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/unknown", rclcpp::SensorDataQoS());
  depth_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/depth_cloud", rclcpp::SensorDataQoS());
  extrinsic_pose_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("grid_map/sensor_pose_extrinsic", 10);

  // 下面把运行时状态全部复位（此时还没收到任何数据）
  md_.occ_need_update_ = false;
  md_.use_cloud_update_ = false;
  md_.has_first_depth_ = false;
  md_.has_ray_pose_ = false;
  md_.has_cloud_ = false;
  md_.image_cnt_ = 0;
  md_.ray_pos_.setZero();
  md_.sliding_map_frame_pos_.setZero();
  md_.ray_q_ = Eigen::Quaterniond::Identity();

  // 计时统计量复位；把“局部更新范围”先设为整张地图
  md_.fuse_time_ = 0.0;
  md_.update_num_ = 0;
  md_.max_fuse_time_ = 0.0;
  md_.local_bound_min_ = mp_.map_bound_min_idx_;
  md_.local_bound_max_ = mp_.map_bound_max_idx_;

  // rand_noise_ = uniform_real_distribution<double>(-0.2, 0.2);
  // rand_noise2_ = normal_distribution<double>(0, 0.2);
  // random_device rd;
  // eng_ = default_random_engine(rd());
}

// 根据“中心格子的编号”反算出地图的上下边界。滑动地图移动后要调用它。
void GridMap::updateMapBoundaryFromIndex()
{
  // 由“中心格子”推出最小/最大格子编号
  mp_.map_bound_min_idx_ = mp_.map_origin_idx_ - mp_.map_voxel_num_ / 2;
  mp_.map_bound_max_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ - Eigen::Vector3i::Ones();

  // 再由格子编号换回世界坐标下的边界
  mp_.map_min_boundary_ = mp_.map_bound_min_idx_.cast<double>() * mp_.resolution_;
  mp_.map_max_boundary_ = (mp_.map_bound_max_idx_.cast<double>() + Eigen::Vector3d::Ones()) * mp_.resolution_;
  mp_.map_origin_ = mp_.map_min_boundary_;
}

// 预计算膨胀用的“偏移表”。
// 思路：以机器人为中心，凡是水平距离小于半径、且高度在上下限内的格子，
// 都记录下来。之后只要按这张表去给障碍“盖章”，就是膨胀。
void GridMap::rebuildInflationOffsets()
{
  // 圆柱半径，以及它在 xy 平面、上下 z 方向各占多少格
  const double double_radius = std::max(0.0, mp_.double_cylinder_radius_);
  const int inf_step_xy = ceil(double_radius / mp_.resolution_);
  const int inf_step_z_up = ceil(mp_.obstacles_inflation_z_up / mp_.resolution_);
  const int inf_step_z_down = ceil(mp_.obstacles_inflation_z_down / mp_.resolution_);

  // 清空旧的偏移表，下面重新枚举
  md_.inflate_offsets_.clear();
  // 在 xy 平面上遍历一个正方形，只保留落在圆内的格子
  for (int x = -inf_step_xy; x <= inf_step_xy; ++x)
    for (int y = -inf_step_xy; y <= inf_step_xy; ++y)
    {
      // 换算成米，判断它离中心是否小于半径
      Eigen::Vector2d offset_xy(x * mp_.resolution_, y * mp_.resolution_);
      if (offset_xy.norm() >= double_radius)
        continue;

      // z 方向按“上膨胀 / 下膨胀”两个不同高度遍历（上下不对称）
      for (int z = -inf_step_z_down; z <= inf_step_z_up; ++z)
        md_.inflate_offsets_.push_back(Eigen::Vector3i(x, y, z));
    }
}

// 把整张地图清空（回到“全部未知”）。滑动距离太大时会整体重置。
void GridMap::resetAllMapData()
{
  // 把占据概率整片填成“未知”
  std::fill(md_.occupancy_buffer_.begin(), md_.occupancy_buffer_.end(), mp_.clamp_min_log_ - mp_.unknown_flag_);
  // 膨胀标志、膨胀计数、命中计数全部清零
  std::fill(md_.occupancy_buffer_inflate_.begin(), md_.occupancy_buffer_inflate_.end(), 0);
  std::fill(md_.occupancy_buffer_inflate_cnt_.begin(), md_.occupancy_buffer_inflate_cnt_.end(), 0);
  std::fill(md_.count_hit_and_miss_.begin(), md_.count_hit_and_miss_.end(), 0);
  std::fill(md_.count_hit_.begin(), md_.count_hit_.end(), 0);
  // 光线遍历用的两个标记数组也全部复位
  std::fill(md_.flag_rayend_.begin(), md_.flag_rayend_.end(), 0);
  std::fill(md_.flag_traverse_.begin(), md_.flag_traverse_.end(), 0);
  md_.touched_voxels_.clear();
  // 清空待处理队列（用一个空队列交换过去）
  std::queue<Eigen::Vector3i> empty;
  std::swap(md_.cache_voxel_, empty);
}

// 把“缓冲区里的一维地址”还原成“全局格子编号”。
// 因为滑动地图会让缓冲区地址和全局编号的对应关系改变，需要这个换算。
void GridMap::hashIdToGlobalIndex(int addr, Eigen::Vector3i& id_g) const
{
  // 先把“一维地址”拆回三维的局部格子编号
  Eigen::Vector3i id_l;
  // 行优先展开的逆运算：先除最大的那一维
  id_l(0) = addr / (mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2));
  id_l(1) = (addr - id_l(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2)) / mp_.map_voxel_num_(2);
  id_l(2) = addr - id_l(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) -
            id_l(1) * mp_.map_voxel_num_(2);

  // 再把局部编号还原成全局编号（要考虑滑动地图的取模回绕）
  for (int i = 0; i < 3; ++i)
  {
    const int min_l = getLocalIndex(mp_.map_bound_min_idx_(i), i);
    int dist = id_l(i) - min_l;
    if (dist < 0)
      dist += mp_.map_voxel_num_(i);
    id_g(i) = mp_.map_bound_min_idx_(i) + dist;
  }
}

// 膨胀的核心：把一个格子按“偏移表”覆盖到周围格子，计数 += delta；
// 计数归零才把标志清零（这就是引用计数防误清的作用）。
void GridMap::updateInflationLayer(const Eigen::Vector3i& id, int delta,
                                   const vector<Eigen::Vector3i>& offsets,
                                   std::vector<int>& cnt_buffer,
                                   std::vector<char>& flag_buffer,
                                   const std::vector<char>* ignore_mask)
{
  // 遍历“偏移表”里的每一个格子
  for (const auto& offset : offsets)
  {
    // 目标格子 = 障碍格子 + 偏移量
    const Eigen::Vector3i inf_id = id + offset;
    // 超出地图范围就跳过
    if (!isInMap(inf_id))
      continue;

    // 取它的内存地址（一维）
    const int addr = toAddress(inf_id);
    // 滑动地图时，仍留在盒内的格子不能撤销膨胀（掩码保护）
    if (ignore_mask && (*ignore_mask)[addr])
      continue;

    // 计数加减 —— 这就是“引用计数”
    cnt_buffer[addr] += delta;
    // 计数不允许为负
    if (cnt_buffer[addr] < 0)
      cnt_buffer[addr] = 0;
    // 只要计数大于 0，就认为这一格被膨胀覆盖
    flag_buffer[addr] = cnt_buffer[addr] > 0 ? 1 : 0;
  }
}

// 上面函数的便捷包装：用默认的偏移表和缓冲区。
void GridMap::updateInflation(const Eigen::Vector3i& id, int delta, const std::vector<char>* ignore_mask)
{
  updateInflationLayer(id, delta, md_.inflate_offsets_, md_.occupancy_buffer_inflate_cnt_,
                       md_.occupancy_buffer_inflate_, ignore_mask);
}

// 写一个格子的新概率；如果这一格“从空变成障碍”或反之，
// 就同步更新膨胀层（+1 或 -1）。
void GridMap::applyOccupancyUpdate(const Eigen::Vector3i& id, double new_log_odds)
{
  // 越界就直接返回
  if (!isInMap(id))
    return;

  const int addr = toAddress(id);
  // 记录更新前后“这一格算不算障碍”
  const bool was_occ = md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_;
  const bool now_occ = new_log_odds > mp_.min_occupancy_log_;

  // 写入新的概率值
  md_.occupancy_buffer_[addr] = new_log_odds;
  // 如果“障碍 / 非障碍”的状态变了，就同步更新膨胀层（+1 或 -1）
  if (was_occ != now_occ)
    updateInflation(id, now_occ ? 1 : -1);
}

// 把单个格子重置为“未知”，并相应地撤销它的膨胀贡献。
void GridMap::resetCellByAddress(int addr)
{
  // 先把内存地址换回全局格子编号
  Eigen::Vector3i id_g;
  hashIdToGlobalIndex(addr, id_g);
  // 如果它原本是障碍，先撤销它在膨胀层的贡献
  if (md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_)
    updateInflation(id_g, -1);

  // 再把这一格恢复成“未知”，并清掉各种标记
  md_.occupancy_buffer_[addr] = mp_.clamp_min_log_ - mp_.unknown_flag_;
  md_.count_hit_[addr] = 0;
  md_.count_hit_and_miss_[addr] = 0;
  md_.flag_rayend_[addr] = 0;
  md_.flag_traverse_[addr] = 0;
}

// 滑动时用的版本：撤销膨胀时要避开“仍留在盒子里”的格子
void GridMap::resetCellByAddressForSliding(int addr, const std::vector<char>& clear_mask)
{
  Eigen::Vector3i id_g;
  hashIdToGlobalIndex(addr, id_g);
  if (md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_)
    // 传入掩码，避免把还留在盒内的格子误清
    updateInflation(id_g, -1, &clear_mask);
}

// 滑动地图：机器人移动超过阈值时，把地图盒子往机器人方向挪。
// 挪的时候要把“滑出盒子”的那一层格子清空（并撤销膨胀），
// 盒内已有内容不搬动——用取模索引让它们“看起来”还在原位。
void GridMap::updateSlidingMap(const Eigen::Vector3d& center)
{
  // 没有启用滑动地图 → 直接返回
  if (!mp_.map_sliding_en_)
    return;

  // 算机器人现在落在哪个格子，以及相对于原中心移动了几格
  Eigen::Vector3i new_origin_idx;
  posToIndex(center, new_origin_idx);
  const Eigen::Vector3i shift_num = new_origin_idx - mp_.map_origin_idx_;
  // 移动距离还不到阈值 → 地图不动（避免频繁重建）
  if (shift_num.cwiseAbs().maxCoeff() < mp_.map_sliding_thresh_vox_)
    return;

  // 一次移动超过整张地图 → 直接整张清空重来
  if ((shift_num.cwiseAbs().array() >= mp_.map_voxel_num_.array()).any())
  {
    resetAllMapData();
    mp_.map_origin_idx_ = new_origin_idx;
    updateMapBoundaryFromIndex();
    md_.local_bound_min_ = mp_.map_bound_min_idx_;
    md_.local_bound_max_ = mp_.map_bound_max_idx_;
    return;
  }

  // 否则只清理“滑出盒子”的那一层：先准备掩码和待清理地址列表
  const int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);
  std::vector<char> clear_mask(buffer_size, 0);
  std::vector<int> clear_addrs;
  clear_addrs.reserve(buffer_size / 8);

  // 小工具：登记一个待清理格子（自动去重）
  auto add_clear_addr = [&](const Eigen::Vector3i& id_l) {
    const int addr = toAddressLocal(id_l);
    if (!clear_mask[addr])
    {
      clear_mask[addr] = 1;
      clear_addrs.push_back(addr);
    }
  };

  // 三个方向分别处理
  for (int dim = 0; dim < 3; ++dim)
  {
    // 这个方向挪了几格；没挪就跳过
    const int shift = shift_num(dim);
    if (shift == 0)
      continue;

    // 往正方向挪 → 从“最小边界”那一侧滑出一层
    if (shift > 0)
    {
      for (int k = 0; k < shift; ++k)
      {
        const int clear_g = mp_.map_bound_min_idx_(dim) + k;
        const int clear_l = getLocalIndex(clear_g, dim);

        for (int a = 0; a < mp_.map_voxel_num_((dim + 1) % 3); ++a)
          for (int b = 0; b < mp_.map_voxel_num_((dim + 2) % 3); ++b)
          {
            Eigen::Vector3i id_l;
            id_l(dim) = clear_l;
            id_l((dim + 1) % 3) = a;
            id_l((dim + 2) % 3) = b;
            add_clear_addr(id_l);
          }
      }
    }
    else
    {
      // 往负方向挪 → 从“最大边界”那一侧滑出一层
      for (int k = 0; k < -shift; ++k)
      {
        const int clear_g = mp_.map_bound_max_idx_(dim) - k;
        const int clear_l = getLocalIndex(clear_g, dim);

        for (int a = 0; a < mp_.map_voxel_num_((dim + 1) % 3); ++a)
          for (int b = 0; b < mp_.map_voxel_num_((dim + 2) % 3); ++b)
          {
            Eigen::Vector3i id_l;
            id_l(dim) = clear_l;
            id_l((dim + 1) % 3) = a;
            id_l((dim + 2) % 3) = b;
            add_clear_addr(id_l);
          }
      }
    }
  }

  // 先撤销这些格子的膨胀贡献（受掩码保护的不动）
  for (int addr : clear_addrs)
    resetCellByAddressForSliding(addr, clear_mask);

  // 再把这些格子的数据彻底清空
  for (int addr : clear_addrs)
  {
    md_.occupancy_buffer_[addr] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    md_.occupancy_buffer_inflate_cnt_[addr] = 0;
    md_.occupancy_buffer_inflate_[addr] = 0;
    md_.count_hit_[addr] = 0;
    md_.count_hit_and_miss_[addr] = 0;
    md_.flag_rayend_[addr] = 0;
    md_.flag_traverse_[addr] = 0;
  }

  // 最后更新地图中心与边界，并把局部范围夹回合法区间
  mp_.map_origin_idx_ = new_origin_idx;
  updateMapBoundaryFromIndex();
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);
}

// 对外提供的清空接口（整张清空 / 只清一个长方体范围）。
void GridMap::resetBuffer()
{
  // 整张清空，并把“局部范围”恢复成整张地图
  resetAllMapData();
  md_.local_bound_min_ = mp_.map_bound_min_idx_;
  md_.local_bound_max_ = mp_.map_bound_max_idx_;
}

void GridMap::resetBuffer(Eigen::Vector3d min_pos, Eigen::Vector3d max_pos)
{
  Eigen::Vector3i min_id, max_id;
  // 把给定的两个世界坐标点转成格子编号
  posToIndex(min_pos, min_id);
  posToIndex(max_pos, max_id);

  boundIndex(min_id);
  boundIndex(max_id);

  // 三层循环，把长方体范围内的每个格子逐个重置
  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
    {
      for (int z = min_id(2); z <= max_id(2); ++z)
      {
        resetCellByAddress(toAddress(x, y, z));
      }
    }
}

// 在“光线遍历”过程中给某个格子打标记（先不急着改概率，只累计计数）。
// occ=1 表示命中，occ=0 表示只是路过。同一格子在一帧里只入队一次。
int GridMap::setCacheOccupancy(Eigen::Vector3d pos, int occ)
{
  // 只接受 1（命中）或 0（空闲）两种标记
  if (occ != 1 && occ != 0)
    return INVALID_IDX;

  // 转成格子编号；超出地图范围就返回“无效”
  Eigen::Vector3i id;
  posToIndex(pos, id);
  if (!isInMap(id))
    return INVALID_IDX;

  // 取它的一维内存地址
  int idx_ctns = toAddress(id);

  // “被观测到”的次数 +1
  md_.count_hit_and_miss_[idx_ctns] += 1;

  // 这一帧第一次碰到它 → 放进待更新队列（之后统一处理）
  if (md_.count_hit_and_miss_[idx_ctns] == 1)
  {
    md_.cache_voxel_.push(id);
  }

  // 如果是“命中”，命中计数也 +1
  if (occ == 1)
    md_.count_hit_[idx_ctns] += 1;

  return idx_ctns;
}

// 深度相机模式：把深度图逐像素反投影成 3D 点（用相机内参和位姿）。
// 太近的像素忽略，太远或读数为 0 的当“该方向没有障碍”（用于清空该方向）。
void GridMap::projectDepthImage()
{
  // md_.proj_points_.clear();
  // 清空投影点计数（下面重新填）
  md_.proj_points_cnt = 0;

  const uint16_t *row_ptr = nullptr;
  // 深度图的宽和高（解码时已去掉行填充，按 cols 紧凑排列）
  const int cols = md_.depth_cols_;
  const int rows = md_.depth_rows_;
  if (cols <= 0 || rows <= 0 ||
      md_.depth_buffer_.size() < static_cast<std::size_t>(cols) * static_cast<std::size_t>(rows))
    return;

  double depth;

  // 传感器姿态的旋转矩阵（把相机系下的点转到世界系）
  Eigen::Matrix3d sensor_r = md_.ray_q_.toRotationMatrix();

  // 按当前深度图尺寸预留容量：不能假设永远是 640x480。
  //   848x480 / 1280x720 等分辨率下，固定 640x480 的数组会越界写。
  const std::size_t projection_capacity =
      scan_planner::depthProjectionCapacity(cols, rows, mp_.skip_pixel_);
  if (md_.proj_points_.size() < projection_capacity)
    md_.proj_points_.resize(projection_capacity);

  // cout << "rotate: " << md_.ray_q_.toRotationMatrix() << endl;
  // std::cout << "pos in proj: " << md_.ray_pos_ << std::endl;

  // 第一帧深度图通常不完整，先跳过不用
  if (!md_.has_first_depth_)
  {
    md_.has_first_depth_ = true;
    return;
  }

  // inv_factor：把整数深度值换算成“米”
  Eigen::Vector3d pt_cur, pt_world;
  const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

  // 逐行扫描（跳过图像边缘的几行）
  for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_)
  {
    // 直接取这一行的裸指针，比逐个元素访问快（紧凑缓冲：第 v 行从 v*cols 开始）
    row_ptr = md_.depth_buffer_.data() + static_cast<std::size_t>(v) * cols + mp_.depth_filter_margin_;

    // 逐列扫描（每隔 skip_pixel 个像素取一个，加快速度）
    for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_; u += mp_.skip_pixel_)
    {
      // 读出该像素的深度原始值
      const uint16_t raw_depth = *row_ptr;
      depth = raw_depth * inv_factor;
      row_ptr = row_ptr + mp_.skip_pixel_;

      // filter depth
      // depth += rand_noise_(eng_);
      // if (depth > 0.01) depth += rand_noise2_(eng_);

      // 0/近距噪点 → unknown 忽略；真实超远回波 → 按最大射程空闲处理。
      switch (scan_planner::classifyDepthPixel(raw_depth, depth,
                                               mp_.depth_filter_mindist_,
                                               mp_.depth_filter_maxdist_))
      {
        case scan_planner::DepthPixelAction::IgnoreUnknown:
          // 0 = 无有效回波；近距噪点也忽略。绝不能按 free 清空整条射线，
          //   否则深度相机零值像素会逐帧擦掉真实障碍。
          continue;
        case scan_planner::DepthPixelAction::FreeAtMaxRange:
          depth = mp_.max_ray_length_ + 0.1;
          break;
        case scan_planner::DepthPixelAction::Measured:
          break;
      }

      // project to world frame
      // 用针孔相机模型：把像素坐标 + 深度反投影成相机坐标系下的 3D 点
      pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
      pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
      pt_cur(2) = depth;

      // 再旋转 + 平移到世界坐标系
      pt_world = sensor_r * pt_cur + md_.ray_pos_;
      // if (!isInMap(pt_world)) {
      //   pt_world = closetPointInMap(pt_world, md_.ray_pos_);
      // }

      // 存进投影点数组，计数 +1
      // 【P11 自过滤】机器人自身周围球内的点不写入地图
      if (mp_.self_filter_radius_ > 0.0 && (pt_world - md_.ray_pos_).norm() < mp_.self_filter_radius_)
        continue;
      if (md_.proj_points_cnt >= static_cast<int>(md_.proj_points_.size()))
        md_.proj_points_.push_back(pt_world);
      else
        md_.proj_points_[md_.proj_points_cnt] = pt_world;
      ++md_.proj_points_cnt;
    }
  }
}

// ==========================================================================
// 【地图更新的核心】raycastProcess：把一帧观测变成概率更新。
//   对每个观测点：
//     1. 判断它在不在图内、离传感器多远，确定它是“命中”还是“到达极限的空闲”
//     2. 从传感器到该点，用 RayCaster 一格一格走，途经格子都记为“空闲”
//     3. 把所有打过标记的格子从队列里取出，统一更新概率：
//        命中多于路过 → 概率上调；否则下调（并夹在上下限之间）
// ==========================================================================
void GridMap::raycastProcess()
{
  // if (md_.proj_points_.size() == 0)
  // 这一帧一个观测点都没有 → 没什么可更新的
  if (md_.proj_points_cnt == 0)
    return;

  // 先让“滑动地图”跟上机器人当前位置
  updateSlidingMap(md_.ray_pos_);

  // 本帧盖过章的格子列表（上一帧结束时已清零，这里再清一次防御）
  md_.touched_voxels_.clear();

  int vox_idx;
  double length;

  // bounding box of updated region
  // 下面初始化“本次更新范围”的包围盒（先设成极端值，后面逐步扩）
  double min_x = mp_.map_max_boundary_(0);
  double min_y = mp_.map_max_boundary_(1);
  double min_z = mp_.map_max_boundary_(2);

  double max_x = mp_.map_min_boundary_(0);
  double max_y = mp_.map_min_boundary_(1);
  double max_z = mp_.map_min_boundary_(2);

  // 射线遍历器；half 用来把格子编号换算到格子中心（+0.5）
  RayCaster raycaster;
  Eigen::Vector3d half = Eigen::Vector3d(0.5, 0.5, 0.5);
  Eigen::Vector3d ray_pt, pt_w;

  // 逐个观测点处理
  for (int i = 0; i < md_.proj_points_cnt; ++i)
  {
    pt_w = md_.proj_points_[i];

    // set flag for projected point

    // 情况一：这个观测点落在地图外
    if (!isInMap(pt_w))
    {
      // 把它拉回到地图边界的交点上
      pt_w = closetPointInMap(pt_w, md_.ray_pos_);

      length = (pt_w - md_.ray_pos_).norm();
      // 如果仍然超过射程 → 截断到最大射程
      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.ray_pos_) / length * mp_.max_ray_length_ + md_.ray_pos_;
      }
      // 这是“最远看到这里” → 标记为空闲
      vox_idx = setCacheOccupancy(pt_w, 0);
    }
    // 情况二：观测点在地图内
    else
    {
      length = (pt_w - md_.ray_pos_).norm();

      // 但离传感器超过射程 → 也只当作空闲（不可信）
      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.ray_pos_) / length * mp_.max_ray_length_ + md_.ray_pos_;
        vox_idx = setCacheOccupancy(pt_w, 0);
      }
      else
      {
        // 射程之内 → 标记为“命中”，说明这里有障碍
        vox_idx = setCacheOccupancy(pt_w, 1);
      }
    }

    // 用这个点来扩大“本次更新范围”的包围盒
    max_x = max(max_x, pt_w(0));
    max_y = max(max_y, pt_w(1));
    max_z = max(max_z, pt_w(2));

    min_x = min(min_x, pt_w(0));
    min_y = min(min_y, pt_w(1));
    min_z = min(min_z, pt_w(2));

    // raycasting between ray origin and point

    // 若这个观测点有效，就沿射线回溯（把途经格子都标成空闲）
    if (vox_idx != INVALID_IDX)
    {
      // 这一帧已经处理过这条射线 → 跳过，省时间
      if (md_.flag_rayend_[vox_idx] == 1)
      {
        continue;
      }
      md_.flag_rayend_[vox_idx] = 1;
      md_.touched_voxels_.push_back(vox_idx);
    }

    // 设置射线：从观测点回到传感器（坐标单位是“格子”）
    raycaster.setInput(pt_w / mp_.resolution_, md_.ray_pos_ / mp_.resolution_);

    // 一格一格往回走
    while (raycaster.step(ray_pt))
    {
      // 当前格子的中心在世界坐标下的位置
      Eigen::Vector3d tmp = (ray_pt + half) * mp_.resolution_;
      length = (tmp - md_.ray_pos_).norm();

      // 沿途格子标记为“空闲” —— 说明这条路上没有障碍
      vox_idx = setCacheOccupancy(tmp, 0);

      if (vox_idx != INVALID_IDX)
      {
        // 这条射线之前已经走过这一格 → 提前结束回溯
        if (md_.flag_traverse_[vox_idx] == 1)
        {
          break;
        }
        md_.flag_traverse_[vox_idx] = 1;
        md_.touched_voxels_.push_back(vox_idx);
      }
    }
  }

  // 本帧射线遍历结束：把盖过章的格子复位，供下一帧使用。
  //   用“本帧列表”而不是全局时间戳，避免 char 回绕和 -1 哨兵碰撞。
  for (int addr : md_.touched_voxels_)
  {
    md_.flag_rayend_[addr] = 0;
    md_.flag_traverse_[addr] = 0;
  }
  md_.touched_voxels_.clear();

  // 把传感器自身的位置也纳入包围盒
  min_x = min(min_x, md_.ray_pos_(0));
  min_y = min(min_y, md_.ray_pos_(1));
  min_z = min(min_z, md_.ray_pos_(2));

  max_x = max(max_x, md_.ray_pos_(0));
  max_y = max(max_y, md_.ray_pos_(1));
  max_z = max(max_z, md_.ray_pos_(2));
  max_z = max(max_z, mp_.ground_height_);

  // 把包围盒换算成格子编号，并夹进合法范围
  posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
  posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);

  // update occupancy cached in queue
  // “局部更新范围”：只更新传感器周围这一块
  Eigen::Vector3d local_range_min = md_.ray_pos_ - mp_.local_update_range_;
  Eigen::Vector3d local_range_max = md_.ray_pos_ + mp_.local_update_range_;

  Eigen::Vector3i min_id, max_id;
  posToIndex(local_range_min, min_id);
  posToIndex(local_range_max, max_id);
  boundIndex(min_id);
  boundIndex(max_id);

  // std::cout << "cache all: " << md_.cache_voxel_.size() << std::endl;

  // 统一处理所有被打过标记的格子
  while (!md_.cache_voxel_.empty())
  {

    // 取出一个格子，同时清掉它的计数
    Eigen::Vector3i idx = md_.cache_voxel_.front();
    int idx_ctns = toAddress(idx);
    md_.cache_voxel_.pop();

    // 多数投票：命中次数 ≥ 路过次数 → 概率上调；否则下调
    double log_odds_update =
        md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns] ? mp_.prob_hit_log_ : mp_.prob_miss_log_;

    // 计数清零，准备下一帧
    md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

    // 已经在上限了 → 不用再更新
    if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_)
    {
      continue;
    }
    // 已经在下限了 → 直接设为下限并跳过
    else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_)
    {
      applyOccupancyUpdate(idx, mp_.clamp_min_log_);
      continue;
    }

    // 判断这个格子是否还在“局部更新范围”内
    bool in_local = idx(0) >= min_id(0) && idx(0) <= max_id(0) && idx(1) >= min_id(1) &&
                    idx(1) <= max_id(1) && idx(2) >= min_id(2) && idx(2) <= max_id(2);
    // 不在范围内 → 强制清成空闲，避免陈旧数据残留
    if (!in_local)
    {
      // 范围外：强制清成空闲后直接进入下一格。
      //   之前少了 continue，会在这个 min 上再加一次本帧增量：
      //   对 miss 会被夹回 min（无影响），对 hit 会留下“一票命中证据”，
      //   高 p_hit 下甚至可能把该格一帧抬成占据。
      applyOccupancyUpdate(idx, mp_.clamp_min_log_);
      continue;
    }

    // 新概率 = 旧概率 + 增量，并夹在上下限之间
    const double new_log_odds =
        std::min(std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
                 mp_.clamp_max_log_);
    // 写回地图（同时会同步更新膨胀层）
    applyOccupancyUpdate(idx, new_log_odds);
  }
}

// 如果观测点跑到地图盒子外面了，就把它拉回到盒子的边界上（求射线与盒子交点）。
Eigen::Vector3d GridMap::closetPointInMap(const Eigen::Vector3d &pt, const Eigen::Vector3d &ray_pos)
{
  // 射线方向，以及到三个方向边界的向量
  Eigen::Vector3d diff = pt - ray_pos;
  Eigen::Vector3d max_tc = mp_.map_max_boundary_ - ray_pos;
  Eigen::Vector3d min_tc = mp_.map_min_boundary_ - ray_pos;

  double min_t = 1000000;

  // 逐轴求“射线到达该方向边界所需的参数 t”，取最小的（最近交点）
  for (int i = 0; i < 3; ++i)
  {
    // 这个方向分量为 0 → 永远碰不到该方向的边界，跳过
    if (fabs(diff[i]) > 0)
    {

      double t1 = max_tc[i] / diff[i];
      if (t1 > 0 && t1 < min_t)
        min_t = t1;

      double t2 = min_tc[i] / diff[i];
      if (t2 > 0 && t2 < min_t)
        min_t = t2;
    }
  }

  // 交点稍微往回收一点，保证结果落在盒子内部
  return ray_pos + (min_t - 1e-3) * diff;
}

// 每 50ms 把当前地图内容发布出去（给 RViz 显示）：
// 占据点云、膨胀点云、地图盒子、深度投影点。没人订阅时会自动跳过。
void GridMap::visCallback()
{
  publishMap();
  publishMapInflate(true);
  publishSlidingMapFrame();
  publishSlidingMapBBox();
  publishDepthCloud();
}

// 每 50ms 触发一次的地图更新入口：
//   没有新数据就直接返回；深度模式先 projectDepthImage()，再 raycastProcess()。
void GridMap::updateOccupancyCallback()
{
  // 没有新数据 → 什么都不做
  if (!md_.occ_need_update_)
    return;

  /* update occupancy */
  // ros::Time t1, t2, t3, t4;
  // t1 = ros::Time::now();

  // 如果不是“点云更新”（也就是深度模式），先把深度图反投影成 3D 点
  if (!md_.use_cloud_update_)
    projectDepthImage();
  // t2 = ros::Time::now();
  // 真正的地图更新：光线遍历 + 概率融合
  raycastProcess();
  // t3 = ros::Time::now();

  // t4 = ros::Time::now();

  // cout << setprecision(7);
  // cout << "t2=" << (t2-t1).toSec() << " t3=" << (t3-t2).toSec() << " t4=" << (t4-t3).toSec() << endl;;

  // md_.fuse_time_ += (t2 - t1).toSec();
  // md_.max_fuse_time_ = max(md_.max_fuse_time_, (t2 - t1).toSec());

  // if (mp_.show_occ_time_)
  //   ROS_WARN("Fusion: cur t = %lf, avg t = %lf, max t = %lf", (t2 - t1).toSec(),
  //            md_.fuse_time_ / md_.update_num_, md_.max_fuse_time_);

  // 处理完毕，清掉“待更新”和“本帧是点云更新”这两个标志
  md_.occ_need_update_ = false;
  md_.use_cloud_update_ = false;
}

// 深度模式的回调（深度图 + 传感器位姿 已按时间对齐后才进来）：
//   存下深度图、算出传感器在世界系的位置和朝向，然后请求一次地图更新。
void GridMap::depthPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr &img,
                                const nav_msgs::msg::Odometry::ConstSharedPtr &pose)
{
  // 不是深度模式就忽略
  if (mp_.sensor_type_ != "depth")
    return;

  /* get depth image */
  // 把 ROS 图像消息转成 OpenCV 图像
  if (!img)
    return;
  // 后续按 16UC1 的裸指针读取；只接受 16UC1 / 32FC1。
  //   其他编码（8UC1、32FC1 以外的浮点格式等）直接忽略，避免按 2 字节越界读。
  if (img->encoding != sensor_msgs::image_encodings::TYPE_16UC1 &&
      img->encoding != sensor_msgs::image_encodings::TYPE_32FC1)
  {
    RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 2000,
                         "[GridMap] unsupported depth encoding '%s'; expected 16UC1/32FC1",
                         img->encoding.c_str());
    return;
  }
  // 解码成"16UC1 原始单位"的紧凑缓冲（等价于原来的 cv_bridge + convertTo）。
  //   32FC1 会按 k_depth_scaling_factor_ 换算成整数单位；行填充在这里被去掉，
  //   下游 projectDepthImage 直接按 cols 索引，不需要再关心 step。
  std::vector<uint16_t> decoded;
  if (!scan_planner::decodeDepthImage(img->encoding, img->data.data(), img->data.size(),
                                      img->width, img->height, img->step,
                                      mp_.k_depth_scaling_factor_, decoded))
  {
    RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 2000,
                         "[GridMap] malformed depth image (%ux%u step=%u enc=%s); ignoring frame",
                         img->width, img->height, img->step, img->encoding.c_str());
    return;
  }
  // 存下深度图，等定时器触发时再统一处理
  md_.depth_buffer_ = std::move(decoded);
  md_.depth_cols_ = static_cast<int>(img->width);
  md_.depth_rows_ = static_cast<int>(img->height);

  /* get pose */
  // 从位姿消息里取出姿态（四元数）
  const geometry_msgs::msg::Pose &sensor_pose = pose->pose.pose;
  Eigen::Quaterniond ray_q(sensor_pose.orientation.w, sensor_pose.orientation.x,
                           sensor_pose.orientation.y, sensor_pose.orientation.z);
  // 四元数退化（全 0）→ 数据无效，忽略
  if (ray_q.norm() < 1e-6)
    return;
  ray_q.normalize();

  // 传感器位置；若配置了外参，则叠加“相机相对机体”的安装偏差
  Eigen::Vector3d ray_pos(sensor_pose.position.x, sensor_pose.position.y, sensor_pose.position.z);
  if (mp_.need_extrinsic_)
  {
    const Eigen::Matrix3d pose_r = ray_q.toRotationMatrix();
    ray_pos += pose_r * mp_.depth_extrinsic_.block<3, 1>(0, 3);
    ray_q = Eigen::Quaterniond(pose_r * mp_.depth_extrinsic_.block<3, 3>(0, 0));
    ray_q.normalize();
  }

  // 把“加过外参之后”的传感器位姿也发出去，方便在 RViz 里核对
  nav_msgs::msg::Odometry extrinsic_pose = *pose;
  extrinsic_pose.pose.pose.position.x = ray_pos.x();
  extrinsic_pose.pose.pose.position.y = ray_pos.y();
  extrinsic_pose.pose.pose.position.z = ray_pos.z();
  extrinsic_pose.pose.pose.orientation.x = ray_q.x();
  extrinsic_pose.pose.pose.orientation.y = ray_q.y();
  extrinsic_pose.pose.pose.orientation.z = ray_q.z();
  extrinsic_pose.pose.pose.orientation.w = ray_q.w();
  extrinsic_pose.child_frame_id =
      pose->child_frame_id.empty() ? "sensor_extrinsic" : pose->child_frame_id + "_extrinsic";
  extrinsic_pose_pub_->publish(extrinsic_pose);

  // 记下传感器位置与朝向；标记本次是“深度更新”
  md_.ray_pos_ = ray_pos;
  md_.ray_q_ = ray_q;
  md_.use_cloud_update_ = false;
  updateSlidingMap(md_.ray_pos_);
  // 传感器在地图内才请求更新；否则不更新
  if (isInMap(md_.ray_pos_))
  {
    md_.has_ray_pose_ = true;
    md_.update_num_ += 1;
    md_.occ_need_update_ = true;
  }
  else
  {
    md_.occ_need_update_ = false;
  }
}

// 激光模式下的“传感器位姿”回调：记录激光传感器在世界系的位置/朝向。
void GridMap::sensorPoseCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &pose_msg)
{
  // 不是激光模式就忽略
  if (mp_.sensor_type_ != "lidar")
    return;

  // 取姿态，做与上面相同的合法性检查和外参变换
  const geometry_msgs::msg::Pose &sensor_pose = pose_msg->pose.pose;
  Eigen::Quaterniond ray_q(sensor_pose.orientation.w, sensor_pose.orientation.x,
                           sensor_pose.orientation.y, sensor_pose.orientation.z);
  if (ray_q.norm() < 1e-6)
    return;
  ray_q.normalize();

  Eigen::Vector3d ray_pos(sensor_pose.position.x, sensor_pose.position.y, sensor_pose.position.z);
  if (mp_.need_extrinsic_)
  {
    const Eigen::Matrix3d pose_r = ray_q.toRotationMatrix();
    ray_pos += pose_r * mp_.lidar_extrinsic_.block<3, 1>(0, 3);
    ray_q = Eigen::Quaterniond(pose_r * mp_.lidar_extrinsic_.block<3, 3>(0, 0));
    ray_q.normalize();
  }
  // 位置里出现 NaN/Inf → 丢弃这一帧
  if (!std::isfinite(ray_pos.x()) || !std::isfinite(ray_pos.y()) || !std::isfinite(ray_pos.z()))
    return;

  // 记下传感器位姿
  md_.ray_pos_ = ray_pos;
  md_.ray_q_ = ray_q;
  md_.has_ray_pose_ = true;
  // 注意：这里只记录，不请求更新；等点云到了再一起处理
  updateSlidingMap(md_.ray_pos_);
}

// 更新平滑后的机体姿态（四元数球面插值指数平滑）。
// body_pose 在真机上约 200 Hz；按实际 dt 计算 alpha，保持约 0.1 s 时间常数
// （设计文档里的 alpha=0.25 是按 50 Hz 写的）。
void GridMap::setBodyAttitude(const Eigen::Quaterniond &q_in)
{
  if (!q_in.coeffs().allFinite()) return;
  const double norm = q_in.norm();
  if (norm < 1e-6) return;
  const Eigen::Quaterniond q = q_in.normalized();

  const rclcpp::Time now = node_->now();
  if (body_attitude_stamp_.nanoseconds() == 0)
  {
    body_q_ = q;  // 第一帧直接采用
  }
  else
  {
    double dt = (now - body_attitude_stamp_).seconds();
    if (dt <= 0.0 || dt > 0.5) dt = 0.02;  // 时钟异常时按 ~50 Hz 兜底
    constexpr double tau = 0.1;            // 约 0.1 s 时间常数
    double alpha = 1.0 - std::exp(-dt / tau);
    alpha = std::clamp(alpha, 0.01, 0.5);
    body_q_ = body_q_.slerp(alpha, q);
    body_q_.normalize();
  }
  body_attitude_stamp_ = now;

  const Eigen::Matrix3d R = body_q_.toRotationMatrix();
  const Eigen::Vector3d f = R.col(0);
  body_pitch_ = std::asin(std::clamp(f.z(), -1.0, 1.0));
  body_yaw_ = std::atan2(f.y(), f.x());
  body_roll_ = std::atan2(R(2, 1), R(2, 2));
}

void GridMap::slidingMapFrameCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &pose)
{
  // 只记录一个位置，供发布 world→sliding_map 的坐标变换
  const geometry_msgs::msg::Point &pos = pose->pose.pose.position;
  md_.sliding_map_frame_pos_ = Eigen::Vector3d(pos.x, pos.y, pos.z);

  // 用同一帧 body_pose 更新机体姿态（后续碰撞查询的俯仰修正用）
  const auto &q_msg = pose->pose.pose.orientation;
  Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  if (q.coeffs().allFinite() && q.norm() > 1e-6)
    setBodyAttitude(q);
}

// 激光模式的回调：把点云转成世界坐标，只保留地图附近的点，
// 存好之后请求一次地图更新。
void GridMap::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &img)
{
  // 不是激光模式就忽略
  if (mp_.sensor_type_ != "lidar")
    return;

  // 还没收到传感器位姿 → 不知道点云在世界系哪儿，先忽略
  if (!md_.has_ray_pose_)
  {
    RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 1000,
                         "[GridMap] no sensor_pose received for lidar cloud update");
    return;
  }

  // 标记“收到过点云”
  md_.has_cloud_ = true;

  // 空点云 → 什么都不做
  if (img->width == 0 || img->height == 0 || img->data.empty())
    return;

  // 直接按 PointCloud2 的字段布局读 x/y/z（替代原来的 pcl::fromROSMsg）。
  //   只接受 float32 —— 与 pcl::PointXYZ 的口径一致；字段缺失/类型不符时整帧丢弃，
  //   避免按错误偏移解引用内存。ROS 2 的点云按小端存放，大端消息直接拒绝。
  if (img->is_bigendian)
  {
    RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 5000,
                         "[GridMap] big-endian point cloud is not supported; ignoring frame");
    return;
  }
  auto float_field_offset = [&img](const char *name, uint32_t &offset) {
    for (const auto &field : img->fields)
    {
      if (field.name != name)
        continue;
      if (field.datatype != sensor_msgs::msg::PointField::FLOAT32)
        return false;
      offset = field.offset;
      return true;
    }
    return false;
  };
  uint32_t off_x = 0, off_y = 0, off_z = 0;
  if (!float_field_offset("x", off_x) || !float_field_offset("y", off_y) ||
      !float_field_offset("z", off_z))
  {
    RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 5000,
                         "[GridMap] cloud has no float32 x/y/z fields; ignoring frame");
    return;
  }
  const std::size_t points_num = static_cast<std::size_t>(img->width) * img->height;
  if (img->point_step < off_x + 4 || img->point_step < off_y + 4 ||
      img->point_step < off_z + 4 || img->data.size() < points_num * img->point_step)
  {
    RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 5000,
                         "[GridMap] malformed point cloud (step=%u size=%zu points=%zu); ignoring frame",
                         img->point_step, img->data.size(), points_num);
    return;
  }

  // 传感器姿态的旋转矩阵（用来把点转到世界系）
  const Eigen::Matrix3d sensor_r = md_.ray_q_.toRotationMatrix();
  const Eigen::Vector3d ray_pos = md_.ray_pos_;
  // 传感器位置异常 → 丢弃本帧
  if (!std::isfinite(ray_pos.x()) || !std::isfinite(ray_pos.y()) || !std::isfinite(ray_pos.z()))
    return;

  // 让地图盒子跟上机器人
  updateSlidingMap(ray_pos);

  // 清空上一帧的投影点
  md_.proj_points_cnt = 0;

  // 逐个点处理
  for (std::size_t i = 0; i < points_num; ++i)
  {
    const uint8_t *base = img->data.data() + i * img->point_step;
    float fx = 0.0f, fy = 0.0f, fz = 0.0f;
    std::memcpy(&fx, base + off_x, sizeof(float));
    std::memcpy(&fy, base + off_y, sizeof(float));
    std::memcpy(&fz, base + off_z, sizeof(float));
    // 跳过无效点（NaN/Inf）
    if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz))
      continue;

    // 把点统一到世界坐标系
    Eigen::Vector3d pt_world;
    // 点云本身已是世界系（如 LIO 输出的 *_world 点云）→ 直接用
    if (mp_.cloud_is_world_)
    {
      pt_world = Eigen::Vector3d(fx, fy, fz);
    }
    else
    {
      // 否则（传感器系点云）用传感器位姿把它旋转平移到世界系
      pt_world = sensor_r * Eigen::Vector3d(fx, fy, fz) + ray_pos;
    }
    // 这个点离传感器多远
    const Eigen::Vector3d devi = pt_world - ray_pos;
    const double ray_length = devi.norm();
    // 【P11 自过滤】传感器周围球内的点（机器人自身腿/机身回波）不写入地图
    if (mp_.self_filter_radius_ > 0.0 && ray_length < mp_.self_filter_radius_)
      continue;
    // 判断它是否落在“局部更新范围”内
    const bool in_local_range =
        fabs(devi(0)) <= mp_.local_update_range_(0) && fabs(devi(1)) <= mp_.local_update_range_(1) &&
        fabs(devi(2)) <= mp_.local_update_range_(2);
    // 不在局部更新范围内、但射线会穿过地图的点仍然有用：
    //   例如 z 较高的背景点可能超出 local_update_range_z，但传感器到它的
    //   射线会穿过地图；保留它可以给地图内的格子提供空闲(miss)证据，
    //   用于清除“后面的背景点被 local range 过滤后留下的”残留。
    //   只有射线完全不经过地图时才丢弃，避免无效点云开销。
    if (!in_local_range && ray_length <= mp_.max_ray_length_ &&
        !raySegmentIntersectsBox(ray_pos, pt_world,
                                 mp_.map_min_boundary_, mp_.map_max_boundary_))
      continue;

    // 预分配的数组满了就自动扩容
    if (md_.proj_points_cnt >= static_cast<int>(md_.proj_points_.size()))
      md_.proj_points_.push_back(pt_world);
    else
      md_.proj_points_[md_.proj_points_cnt] = pt_world;

    // 投影点计数 +1
    md_.proj_points_cnt++;
  }

  // 一个点都没留下 → 不用更新
  if (md_.proj_points_cnt == 0)
    return;

  // 标记“本帧用点云更新”，并请求一次地图更新
  md_.use_cloud_update_ = true;
  md_.occ_need_update_ = true;
}

// 把一组世界系点以 xyz（float32）点云发出去。
//   这是 pcl::toROSMsg 的等价替代：只做序列化，不含任何算法，因此不需要 PCL。
//   发布器类型固定为 PointCloud2；订阅者（RViz / record_raw_bag）看到的消息格式
//   与原来一致（x/y/z 三个 float32 字段，point_step=12）。
void GridMap::publishPointCloud(const vector<Eigen::Vector3d> &points,
                                const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pub)
{
  if (!pub)
    return;

  sensor_msgs::msg::PointCloud2 cloud_msg;
  sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");
  for (const auto &p : points)
  {
    *iter_x = static_cast<float>(p.x());
    *iter_y = static_cast<float>(p.y());
    *iter_z = static_cast<float>(p.z());
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  cloud_msg.header.frame_id = mp_.frame_id_;
  cloud_msg.header.stamp = node_->now();
  pub->publish(cloud_msg);
}

// 把“判定为障碍”的格子导出成点云，发布到 grid_map/occupancy 供 RViz 显示。
void GridMap::publishMap()
{
  // 没有订阅者就不做（省算力）
  if (map_pub_->get_subscription_count() == 0)
    return;

  vector<Eigen::Vector3d> points;
  Eigen::Vector3i min_cut = mp_.map_bound_min_idx_;
  Eigen::Vector3i max_cut = mp_.map_bound_max_idx_;

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.min_occupancy_log_)
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
          continue;
        points.push_back(pos);
      }

  publishPointCloud(points, map_pub_);
}

void GridMap::publishMapInflate(bool /*all_info*/)
{
  // 没有订阅者就跳过
  if (map_inf_pub_->get_subscription_count() == 0)
    return;

  vector<Eigen::Vector3d> points;
  Eigen::Vector3i min_cut = mp_.map_bound_min_idx_;
  Eigen::Vector3i max_cut = mp_.map_bound_max_idx_;

  const std::vector<char> &inflate_buffer = md_.occupancy_buffer_inflate_;
  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (inflate_buffer[toAddress(x, y, z)] == 0)
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
          continue;

        points.push_back(pos);
      }

  publishPointCloud(points, map_inf_pub_);
}

// 只把膨胀层降采样后发布到新话题；原 /grid_map/occupancy_inflate 保持全分辨率。
void GridMap::publishInflateDownsampled()
{
  auto pub = map_inf_downsampled_pub_;
  if (!pub || pub->get_subscription_count() == 0)
    return;

  const double max_point_z = md_.has_ray_pose_
                                 ? md_.ray_pos_(2) + mp_.vis_height_
                                 : std::numeric_limits<double>::infinity();

  auto occupied = [this](int x, int y, int z) {
    return md_.occupancy_buffer_inflate_[toAddress(x, y, z)] != 0;
  };

  const std::vector<Eigen::Vector3d> points =
      scan_planner::collectVoxelizedCloud(
          mp_.map_bound_min_idx_, mp_.map_bound_max_idx_,
          mp_.resolution_, mp_.publish_voxel_size_, mp_.publish_surface_only_,
          max_point_z, occupied, publish_block_grid_);
  publishPointCloud(points, pub);
}

void GridMap::publishSlidingMapFrame()
{
  // 没配置框架名就跳过
  if (mp_.sliding_map_frame_id_.empty())
    return;

  // 构造一个“世界系 → 滑动地图系”的平移变换
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = node_->now();
  transform.header.frame_id = mp_.frame_id_;
  transform.child_frame_id = mp_.sliding_map_frame_id_;
  transform.transform.translation.x = md_.sliding_map_frame_pos_.x();
  transform.transform.translation.y = md_.sliding_map_frame_pos_.y();
  transform.transform.translation.z = md_.sliding_map_frame_pos_.z();
  transform.transform.rotation.w = 1.0;
  // 广播出去（RViz 里就能看到滑动地图的原点）
  tf_broadcaster_->sendTransform(transform);
}

void GridMap::publishSlidingMapBBox()
{
  // 没有订阅者就跳过
  if (sliding_map_bbox_pub_->get_subscription_count() == 0)
    return;

  // 构造一个“线段列表”Marker，用来画长方体的 12 条棱
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = mp_.frame_id_;
  marker.header.stamp = node_->now();
  marker.ns = "sliding_map";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.04;
  marker.color.r = 0.0;
  marker.color.g = 0.8;
  marker.color.b = 1.0;
  marker.color.a = 1.0;

  // 取出长方体的最小/最大两个角点，据此算出 8 个顶点
  const Eigen::Vector3d& min_pt = mp_.map_min_boundary_;
  const Eigen::Vector3d& max_pt = mp_.map_max_boundary_;
  Eigen::Vector3d corners[8] = {
      {min_pt.x(), min_pt.y(), min_pt.z()},
      {max_pt.x(), min_pt.y(), min_pt.z()},
      {max_pt.x(), max_pt.y(), min_pt.z()},
      {min_pt.x(), max_pt.y(), min_pt.z()},
      {min_pt.x(), min_pt.y(), max_pt.z()},
      {max_pt.x(), min_pt.y(), max_pt.z()},
      {max_pt.x(), max_pt.y(), max_pt.z()},
      {min_pt.x(), max_pt.y(), max_pt.z()},
  };

  // 小工具：把一个顶点加进 Marker 的点列表
  auto pushPoint = [&](const Eigen::Vector3d& p) {
    geometry_msgs::msg::Point point;
    point.x = p.x();
    point.y = p.y();
    point.z = p.z();
    marker.points.push_back(point);
  };

  // 12 条棱分别由哪两个顶点相连
  const int edges[12][2] = {
      {0, 1}, {1, 2}, {2, 3}, {3, 0},
      {4, 5}, {5, 6}, {6, 7}, {7, 4},
      {0, 4}, {1, 5}, {2, 6}, {3, 7},
  };

  // 逐条棱把两个端点加进去
  for (const auto& edge : edges)
  {
    pushPoint(corners[edge[0]]);
    pushPoint(corners[edge[1]]);
  }

  // 发布这个长方体线框
  sliding_map_bbox_pub_->publish(marker);
}

void GridMap::publishUnknown()
{
  vector<Eigen::Vector3d> points;

  // 只遍历“本次更新过的范围”（比扫整张图快得多）
  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  boundIndex(max_cut);
  boundIndex(min_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {

        // 概率比下限还低 → 说明这一格从来没被观测过，属于“未知”
        if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.clamp_min_log_ - 1e-3)
        {
          Eigen::Vector3d pos;
          indexToPos(Eigen::Vector3i(x, y, z), pos);
          if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
            continue;

          points.push_back(pos);
        }
      }

  // 发布未知区域点云
  publishPointCloud(points, unknown_pub_);
}

// 下面三个是一句话的小查询接口：有没有位姿 / 有没有深度观测 / 地图原点在哪
bool GridMap::odomValid() { return md_.has_ray_pose_; }

bool GridMap::hasDepthObservation() { return md_.has_first_depth_; }

Eigen::Vector3d GridMap::getOrigin() { return mp_.map_origin_; }

// int GridMap::getVoxelNum() {
//   return mp_.map_voxel_num_[0] * mp_.map_voxel_num_[1] * mp_.map_voxel_num_[2];
// }

// 返回地图的原点与尺寸
void GridMap::getRegion(Eigen::Vector3d &ori, Eigen::Vector3d &size)
{
  ori = mp_.map_origin_, size = mp_.map_size_;
}

// GridMap

// 把“深度图反投影出的点云”发出去（调试用）
void GridMap::publishDepthCloud()
{
  // 没人订阅、或没有投影点 → 直接跳过
  if (depth_cloud_pub_->get_subscription_count() == 0)
    return;

  if (md_.proj_points_cnt == 0)
    return;

  // 把投影点逐个搬进待发布点集（只取前 proj_points_cnt 个有效点）
  vector<Eigen::Vector3d> points;
  points.reserve(static_cast<std::size_t>(md_.proj_points_cnt));
  for (int i = 0; i < md_.proj_points_cnt; ++i)
    points.push_back(md_.proj_points_[i]);

  publishPointCloud(points, depth_cloud_pub_);
}
