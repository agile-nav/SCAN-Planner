# ============================================================================
# 文件：plan_env/CMakeLists.txt —— 构建脚本
#
# 【这个包会生成什么】
#   一个静态库 libplan_env（由 grid_map.cpp + raycast.cpp 编译而成），
#   供规划器、A*、B 样条优化器共同使用（它们都要查地图）。
#
# 【依赖】message_filters（深度图与位姿的时间对齐）、Eigen、tf2、
#          以及各种 ROS 消息类型。点云 / 深度图的解析在本包内完成，
#          不依赖 PCL、OpenCV 或 cv_bridge。
# ============================================================================
cmake_minimum_required(VERSION 3.8)
project(plan_env)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

# 只编译两个源文件，打包成库 plan_env。
add_library(plan_env src/grid_map.cpp src/raycast.cpp)
target_include_directories(plan_env PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(plan_env
  geometry_msgs message_filters nav_msgs rclcpp
  sensor_msgs tf2 tf2_ros visualization_msgs
)
target_link_libraries(plan_env Eigen3::Eigen)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_depth_projection_utils test/test_depth_projection_utils.cpp)
  target_include_directories(test_depth_projection_utils PRIVATE include)

  # 发布点云降采样的纯函数：stride / 块质心 / 外皮 / 高度过滤
  ament_add_gtest(test_publish_downsample_utils test/test_publish_downsample_utils.cpp)
  target_include_directories(test_publish_downsample_utils PRIVATE include)
  target_link_libraries(test_publish_downsample_utils Eigen3::Eigen)

  # B1/B2 回归：GridMap 射线更新（out-of-local hit → min；连续 300 帧不跳帧）
  ament_add_gtest(test_grid_map_raycast test/test_grid_map_raycast.cpp)
  if(TARGET test_grid_map_raycast)
    target_include_directories(test_grid_map_raycast PRIVATE include)
    ament_target_dependencies(test_grid_map_raycast
      geometry_msgs message_filters nav_msgs rclcpp sensor_msgs tf2 tf2_ros visualization_msgs)
    target_link_libraries(test_grid_map_raycast plan_env Eigen3::Eigen)
  endif()
endif()

install(TARGETS plan_env EXPORT export_plan_env
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_plan_env HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Eigen3 geometry_msgs message_filters nav_msgs rclcpp sensor_msgs tf2 tf2_ros
  visualization_msgs)
ament_package()
