# ============================================================================
# 文件：bspline_opt/CMakeLists.txt —— 构建脚本
#
# 【这个包会生成什么】
#   一个静态库 libbspline_opt（B 样条表示 + 轨迹优化器），
#   供规划器主程序调用。
#
# 【依赖】path_searching（要用 A* 算避障方向）、plan_env（查障碍）、Eigen、rclcpp
# ============================================================================
cmake_minimum_required(VERSION 3.8)
project(bspline_opt)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(path_searching REQUIRED)
find_package(plan_env REQUIRED)
find_package(rclcpp REQUIRED)

# 由三个源文件编译成库：B 样条、优化器、梯度下降工具。
add_library(bspline_opt
  src/uniform_bspline.cpp
  src/bspline_optimizer.cpp
  src/gradient_descent_optimizer.cpp)
target_include_directories(bspline_opt PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(bspline_opt path_searching plan_env rclcpp)
target_link_libraries(bspline_opt Eigen3::Eigen)

install(TARGETS bspline_opt EXPORT export_bspline_opt
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_bspline_opt HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 path_searching plan_env rclcpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
# 注册一个单元测试，用来验证 B 样条的求值和求导是否正确。
  ament_add_gtest(test_uniform_bspline test/test_uniform_bspline.cpp)
  if(TARGET test_uniform_bspline)
    target_link_libraries(test_uniform_bspline bspline_opt Eigen3::Eigen)
  endif()

  # refine_optimize 的"不安全就加权重试"逻辑：验证重试真的发生
  ament_add_gtest(test_refine_retry test/test_refine_retry.cpp)
  if(TARGET test_refine_retry)
    # plan_env 是静态库，需一并带上它的依赖（message_filters/tf2 等）
    ament_target_dependencies(test_refine_retry plan_env rclcpp)
    target_link_libraries(test_refine_retry bspline_opt Eigen3::Eigen)
  endif()

  # A3 回归：碰撞段内“部分控制点与 A* 路径无交点”时，不得写入随机方向；
  #   同时锁定 flag_temp <-> direction 的单一真相与传播种子语义。
  ament_add_gtest(test_rebound_directions test/test_rebound_directions.cpp)
  if(TARGET test_rebound_directions)
    ament_target_dependencies(test_rebound_directions plan_env rclcpp)
    target_link_libraries(test_rebound_directions bspline_opt Eigen3::Eigen)
  endif()
endif()

ament_package()
