// ============================================================================
// test_grid_map_raycast.cpp
//
// 【B1/B2 回归】
//   B1：局部范围外的 hit 格必须被强制清成 min，不能留下 min+hit 的“一票证据”。
//   B2：连续 300 帧，射线沿途的格子每帧都要被标记为 miss（不能因为
//       flag 时间戳回绕/哨兵碰撞而跳帧）。
//
// 测试直接驱动 GridMap::raycastProcess()，不经过 ROS 话题/定时器。
// ============================================================================
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <plan_env/grid_map.h>

#include <Eigen/Eigen>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <cstring>
#include <memory>
#include <string>
#include <vector>

// GridMap 在全局命名空间；friend 声明也指向全局的 GridMapTestAccess。
class GridMapTestAccess
{
public:
  static void setInput(GridMap &map, const Eigen::Vector3d &ray_pos,
                       const std::vector<Eigen::Vector3d> &points)
  {
    map.md_.ray_pos_ = ray_pos;
    map.md_.proj_points_.assign(points.begin(), points.end());
    map.md_.proj_points_cnt = static_cast<int>(points.size());
  }

  static void setSensorPose(GridMap &map, const Eigen::Vector3d &ray_pos)
  {
    map.md_.ray_pos_ = ray_pos;
    map.md_.ray_q_.setIdentity();
    map.md_.has_ray_pose_ = true;
  }

  static void cloud(GridMap &map,
                    const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
  {
    map.cloudCallback(msg);
  }

  static int projCount(GridMap &map) { return map.md_.proj_points_cnt; }

  static Eigen::Vector3d projPoint(GridMap &map, int i)
  {
    return map.md_.proj_points_[static_cast<std::size_t>(i)];
  }

  static void raycast(GridMap &map) { map.raycastProcess(); }

  static int address(GridMap &map, const Eigen::Vector3d &p)
  {
    Eigen::Vector3i id;
    map.posToIndex(p, id);
    return map.toAddress(id);
  }

  static double buffer(GridMap &map, const Eigen::Vector3d &p)
  {
    return map.md_.occupancy_buffer_[address(map, p)];
  }

  static void setBuffer(GridMap &map, const Eigen::Vector3d &p, double value)
  {
    map.md_.occupancy_buffer_[address(map, p)] = value;
  }

  static double clampMin(GridMap &map) { return map.mp_.clamp_min_log_; }
};

namespace
{

struct Fixture
{
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<GridMap> map;

  explicit Fixture(const std::string &name)
  {
    std::vector<rclcpp::Parameter> params{
        rclcpp::Parameter("grid_map.resolution", 0.1),
        rclcpp::Parameter("grid_map.sliding_map_size_x", 5.0),
        rclcpp::Parameter("grid_map.sliding_map_size_y", 5.0),
        rclcpp::Parameter("grid_map.sliding_map_size_z", 5.0),
        rclcpp::Parameter("grid_map.local_update_range_x", 5.0),
        rclcpp::Parameter("grid_map.local_update_range_y", 5.0),
        rclcpp::Parameter("grid_map.local_update_range_z", 2.5),
        rclcpp::Parameter("grid_map.obstacles_inflation_z_up", 0.1),
        rclcpp::Parameter("grid_map.obstacles_inflation_z_down", 0.1),
        rclcpp::Parameter("grid_map.double_cylinder_radius", 0.2),
        rclcpp::Parameter("grid_map.double_cylinder_offset", 0.0),
        rclcpp::Parameter("grid_map.fx", 100.0),
        rclcpp::Parameter("grid_map.fy", 100.0),
        rclcpp::Parameter("grid_map.cx", 320.0),
        rclcpp::Parameter("grid_map.cy", 240.0),
        rclcpp::Parameter("grid_map.depth_filter_maxdist", 5.0),
        rclcpp::Parameter("grid_map.depth_filter_mindist", 0.1),
        rclcpp::Parameter("grid_map.depth_filter_margin", 0),
        rclcpp::Parameter("grid_map.k_depth_scaling_factor", 1000.0),
        rclcpp::Parameter("grid_map.skip_pixel", 1),
        rclcpp::Parameter("grid_map.p_hit", 0.85),
        rclcpp::Parameter("grid_map.p_miss", 0.30),
        rclcpp::Parameter("grid_map.p_min", 0.12),
        rclcpp::Parameter("grid_map.p_max", 0.98),
        rclcpp::Parameter("grid_map.p_occ", 0.80),
        rclcpp::Parameter("grid_map.max_ray_length", 5.0),
        rclcpp::Parameter("grid_map.sensor_type", "lidar"),
        rclcpp::Parameter("grid_map.cloud_is_world", true),
        rclcpp::Parameter("grid_map.need_extrinsic", false),
        rclcpp::Parameter("grid_map.map_sliding_en", false),
        rclcpp::Parameter("grid_map.ground_height", 0.0),
        rclcpp::Parameter("grid_map.frame_id", "world"),
        rclcpp::Parameter("grid_map.vis_height", 0.3),
        rclcpp::Parameter("grid_map.publish_rate", 20.0),
    };
    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    node = std::make_shared<rclcpp::Node>(name, options);
    map = std::make_shared<GridMap>();
    map->initMap(node.get());
  }
};

// 构造一个最简 PointCloud2，供 cloudCallback 的过滤测试使用。
sensor_msgs::msg::PointCloud2::SharedPtr makeCloud(
    const std::vector<Eigen::Vector3d> &points)
{
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  msg->header.frame_id = "world";
  msg->height = 1;
  msg->width = static_cast<uint32_t>(points.size());
  msg->point_step = 3 * sizeof(float);
  msg->row_step = msg->point_step * msg->width;
  msg->is_dense = true;
  msg->fields.resize(3);
  const char *names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i)
  {
    msg->fields[i].name = names[i];
    msg->fields[i].offset = static_cast<uint32_t>(i * sizeof(float));
    msg->fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    msg->fields[i].count = 1;
  }
  msg->data.resize(msg->row_step);
  for (std::size_t i = 0; i < points.size(); ++i)
  {
    float xyz[3] = {static_cast<float>(points[i].x()),
                    static_cast<float>(points[i].y()),
                    static_cast<float>(points[i].z())};
    std::memcpy(msg->data.data() + i * msg->point_step, xyz, sizeof(xyz));
  }
  return msg;
}

// B1：局部范围外的 hit 格，最终必须是 min，而不是 min+hit。
TEST(GridMapRaycast, OutOfLocalHitEndsAtMin)
{
  Fixture fx("grid_map_raycast_b1");
  const Eigen::Vector3d sensor(0.05, 0.05, 0.55);
  // z=4.05 > sensor_z + local_update_range_z (0.55+2.5=3.05) → out of local
  const Eigen::Vector3d hit(0.05, 0.05, 4.05);

  GridMapTestAccess::setInput(*fx.map, sensor, {hit});
  GridMapTestAccess::raycast(*fx.map);

  const double value = GridMapTestAccess::buffer(*fx.map, hit);
  EXPECT_NEAR(value, GridMapTestAccess::clampMin(*fx.map), 1e-9)
      << "out-of-local 的 hit 格应被强制清成 min；min+hit="
      << (GridMapTestAccess::clampMin(*fx.map) + 1.7346);
}

// B2：连续 300 帧，每帧用一条**新的**射线（端点/途经格都是从未访问过的格子）。
//   旧实现的时间戳在 -1 帧会和“未访问”的 -1 哨兵碰撞：端点是新格子 → 整条射线
//   被 continue 跳过；即使不跳过，第一个途经格也是新格子 → 立刻 break。
//   两种情况下 probe 都不会被标记 miss，测试就会失败。
TEST(GridMapRaycast, NoSkipFor300Frames)
{
  Fixture fx("grid_map_raycast_b2");
  constexpr double kMid = 0.0;  // 低于占据阈值，仅用于观察 miss 是否发生

  for (int frame = 0; frame < 300; ++frame)
  {
    // 每条射线换一个 y/z，保证端点和途经格都是“从未访问过”的新格子
    const double y = -2.0 + 0.1 * (frame % 40);  // 保持在地图 y∈[-2.5,2.5] 内
    const double z = 0.55 + 0.1 * ((frame / 40) % 8);
    const Eigen::Vector3d sensor(0.05, y, z);
    const Eigen::Vector3d endpoint(2.05, y, z);
    const Eigen::Vector3d probe(1.05, y, z);  // 射线途经格（不是端点）

    GridMapTestAccess::setInput(*fx.map, sensor, {endpoint});
    GridMapTestAccess::setBuffer(*fx.map, probe, kMid);
    GridMapTestAccess::raycast(*fx.map);

    const double after = GridMapTestAccess::buffer(*fx.map, probe);
    EXPECT_LT(after, kMid - 1e-6)
        << "frame " << frame << "：新途经格没有被标记为 miss（射线被跳过了）";
  }
}


// 局部范围外的高点：它自己不在 local range 内，但传感器到它的射线会穿过地图。
// 这种点不能因为“不在 local range”就丢弃，否则 z 较高的背景点无法给地图内
// 的格子提供 miss 证据（会留下人走过后的残留障碍）。
TEST(GridMapCloudFilter, KeepsHighPointWhoseRayCrossesMap)
{
  Fixture fx("grid_map_cloud_filter_high");
  const Eigen::Vector3d sensor(0.05, 0.05, 0.55);
  const Eigen::Vector3d high(0.05, 0.05, 4.05);  // local z 之外，但在地图和 max_ray 内

  GridMapTestAccess::setSensorPose(*fx.map, sensor);
  GridMapTestAccess::cloud(*fx.map, makeCloud({high}));

  ASSERT_EQ(GridMapTestAccess::projCount(*fx.map), 1)
      << "射线会穿过地图的局部范围外高点应被保留";
  EXPECT_NEAR(GridMapTestAccess::projPoint(*fx.map, 0).z(), 4.05, 1e-6);

  // 这条保留下来的射线还必须真的能给路径上的格子提供 miss。
  const Eigen::Vector3d probe(0.05, 0.05, 1.05);
  GridMapTestAccess::setBuffer(*fx.map, probe, 0.0);
  GridMapTestAccess::raycast(*fx.map);
  EXPECT_LT(GridMapTestAccess::buffer(*fx.map, probe), -0.5)
      << "高处背景点应沿射线给低处格子提供 miss 证据";
}

}  // namespace

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
