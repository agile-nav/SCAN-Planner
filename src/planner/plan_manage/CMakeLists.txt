# ============================================================================
# 文件：CMakeLists.txt —— 构建脚本（告诉编译器要编译出哪些程序）
#
# 【这个文件是干什么的】
#   colcon build 时会读这个文件，决定：
#     1. 需要依赖哪些其他包（find_package）
#     2. 要生成哪些可执行程序（add_executable）
#     3. 哪些文件要安装到 share 目录（install）
#
# 【本包会生成 5 个可执行程序】
#   scan_planner_node     规划器主程序（最重要）
#   closed_loop_controller 闭环控制器
#   open_loop_controller   开环控制器
#   quadruped_kinematic_sim      假机器人
#   quadruped_gait_publisher     步态动画
# ============================================================================
cmake_minimum_required(VERSION 3.8)
# 注意：包名叫 scan_planner，但目录名是 plan_manage（两者不一致是历史原因）。
# 所有 launch / config 里引用包名时都用 scan_planner。
project(scan_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

# 仿真烟测默认不跑：它要起完整仿真栈，耗时长且依赖 DDS/运行时环境。
# 需要时用 -DENABLE_SIM_TESTS=ON 构建，再 colcon test --ctest-args -L sim。
option(ENABLE_SIM_TESTS "Enable simulation smoke tests in CTest" OFF)
find_package(ament_index_cpp REQUIRED)
find_package(bspline_opt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(path_searching REQUIRED)
find_package(plan_env REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(scan_planner_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(traj_utils REQUIRED)
find_package(visualization_msgs REQUIRED)

set(scan_planner_dependencies
  ament_index_cpp bspline_opt geometry_msgs nav_msgs path_searching plan_env
  rclcpp rcl_interfaces scan_planner_msgs sensor_msgs std_msgs std_srvs tf2 tf2_geometry_msgs tf2_ros
  traj_utils visualization_msgs)

add_executable(scan_planner_node
  src/scan_planner_node.cpp
  src/scan_replan_fsm.cpp
  src/planner_manager.cpp)
target_include_directories(scan_planner_node PRIVATE include)
ament_target_dependencies(scan_planner_node ${scan_planner_dependencies})
target_link_libraries(scan_planner_node Eigen3::Eigen)

# 下面用一个循环批量生成 4 个较小的可执行程序，它们的依赖是一样的。
foreach(target open_loop_controller closed_loop_controller quadruped_kinematic_sim quadruped_gait_publisher)
  add_executable(${target} src/${target}.cpp)
  target_include_directories(${target} PRIVATE include)
  ament_target_dependencies(${target}
    bspline_opt geometry_msgs nav_msgs rclcpp scan_planner_msgs sensor_msgs
    std_msgs tf2 tf2_geometry_msgs tf2_ros)
  target_link_libraries(${target} Eigen3::Eigen)
endforeach()

# 安装规则：可执行程序装到 lib/scan_planner，头文件装到 include，
# launch/config 装到 share/scan_planner（运行时靠它找参数文件和启动脚本）。
install(TARGETS
  scan_planner_node open_loop_controller closed_loop_controller
  quadruped_kinematic_sim quadruped_gait_publisher
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(FILES launch/default.rviz DESTINATION share/${PROJECT_NAME}/rviz OPTIONAL)
install(PROGRAMS
  scripts/keypoint_recorder.py
  scripts/reference_path_publisher.py
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/mock_global_planner.py
  DESTINATION lib/${PROJECT_NAME} OPTIONAL)

# 如果开启测试（colcon test），就注册两个“启动测试”。
# 它们只检查程序能不能正常启动，不检查规划结果对不对。
# 下面另外还有参考路径/参考坐标系相关的单元测试与启动测试。
if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_planner_startup.py TIMEOUT 30)
  add_launch_test(test/test_waypoint_parameters.py TIMEOUT 30)
  add_launch_test(test/test_degrade_external_launch.py TIMEOUT 30)

  # ---- 参考路径 / 参考坐标系相关的测试 ----
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # 两个 C++ 单测：直接测纯函数，不需要起节点
  ament_add_gtest(test_reference_path_utils test/test_reference_path_utils.cpp)
  target_include_directories(test_reference_path_utils PRIVATE include)
  ament_target_dependencies(test_reference_path_utils geometry_msgs nav_msgs tf2_geometry_msgs)
  target_link_libraries(test_reference_path_utils Eigen3::Eigen)
  ament_add_gtest(test_reference_frame_utils test/test_reference_frame_utils.cpp)
  target_include_directories(test_reference_frame_utils PRIVATE include)
  ament_target_dependencies(test_reference_frame_utils geometry_msgs)
  target_link_libraries(test_reference_frame_utils Eigen3::Eigen)

  # 重试退避的纯函数单测：失败次数 -> 等待间隔，以及闸门判定
  ament_add_gtest(test_replan_retry test/test_replan_retry.cpp)
  target_include_directories(test_replan_retry PRIVATE include)

  # 轨迹复用闸门：轨迹走完后 Case B 不能再采样（空段/死循环回归）
  ament_add_gtest(test_trajectory_reuse test/test_trajectory_reuse.cpp)
  target_include_directories(test_trajectory_reuse PRIVATE include)

  # 任务状态话题的判定纯函数：优先级顺序、单发语义、pause/idle 互斥
  ament_add_gtest(test_task_status test/test_task_status.cpp)
  target_include_directories(test_task_status PRIVATE include)

  # 目标降级的同心环几何：接受/拒绝、环密度、由近到远顺序
  ament_add_gtest(test_goal_degrade_utils test/test_goal_degrade_utils.cpp)
  target_include_directories(test_goal_degrade_utils PRIVATE include)
  target_link_libraries(test_goal_degrade_utils Eigen3::Eigen)

  # 全局引导空间采样：点太少减小步长，点太多增大步长，ts 不变
  ament_add_gtest(test_guide_sampling_utils test/test_guide_sampling_utils.cpp)
  target_include_directories(test_guide_sampling_utils PRIVATE include)

  # 局部目标纯函数：前视夹紧、路径投影、前视点被占/兜底点选择
  ament_add_gtest(test_local_target_utils test/test_local_target_utils.cpp)
  target_include_directories(test_local_target_utils PRIVATE include)
  target_link_libraries(test_local_target_utils Eigen3::Eigen)

  # 控制器 1 Hz 诊断 JSON：纯序列化，不依赖 ROS/控制器实例
  ament_add_gtest(test_controller_diagnostics test/test_controller_diagnostics.cpp)
  target_include_directories(test_controller_diagnostics PRIVATE include)

  # 地形速度：路径坡度/台阶判定、滞回、slew
  ament_add_gtest(test_terrain_speed_governor test/test_terrain_speed_governor.cpp)
  target_include_directories(test_terrain_speed_governor PRIVATE include)
  target_link_libraries(test_terrain_speed_governor Eigen3::Eigen)

  ament_add_gtest(test_terrain_speed_mode test/test_terrain_speed_mode.cpp)
  target_include_directories(test_terrain_speed_mode PRIVATE include)
  target_link_libraries(test_terrain_speed_mode Eigen3::Eigen)

  # A1 回归：refine 后的 z 修复必须作用在“被检查的那条曲线”上。
  #   把 planner_manager.cpp 直接编进测试目标，驱动 validateAndRepairFinalZ()。
  ament_add_gtest(test_final_z_repair test/test_final_z_repair.cpp src/planner_manager.cpp)
  if(TARGET test_final_z_repair)
    target_include_directories(test_final_z_repair PRIVATE include)
    ament_target_dependencies(test_final_z_repair ${scan_planner_dependencies})
    target_link_libraries(test_final_z_repair Eigen3::Eigen)
  endif()

  # A2 回归：后撤轨迹必须真正穿过 start/target，首尾静止，且峰值不超限。
  ament_add_gtest(test_escape_backup test/test_escape_backup.cpp src/planner_manager.cpp)
  if(TARGET test_escape_backup)
    target_include_directories(test_escape_backup PRIVATE include)
    ament_target_dependencies(test_escape_backup ${scan_planner_dependencies})
    target_link_libraries(test_escape_backup Eigen3::Eigen)
  endif()

  # Python 单测临时关掉 pytest 插件自动加载，避免环境里的第三方插件干扰
  set(_pytest_disable_plugin_autoload "$ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD}")
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} "1")
  ament_add_pytest_test(
    test_reference_path_publisher_unit
    test/test_reference_path_publisher_unit.py
    PYTHON_EXECUTABLE /usr/bin/python3
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  # 机型档案完整性：字段齐全、几何自洽、A2 实机定稿值不被误改
  ament_add_pytest_test(
    test_robot_profiles
    test/test_robot_profiles.py
    PYTHON_EXECUTABLE /usr/bin/python3
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  # 任务状态相关配置默认值：emergency_stop_timeout=30s、max_replan_fail_count>=1
  ament_add_pytest_test(
    test_fsm_config
    test/test_fsm_config.py
    PYTHON_EXECUTABLE /usr/bin/python3
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} "${_pytest_disable_plugin_autoload}")

  # 启动测试：把发布器 / 规划器真正起起来，验证动态 TF / 急停超时下的行为
  add_launch_test(test/test_reference_path_publisher_launch.py TIMEOUT 30)
  add_launch_test(test/test_dynamic_reference_tf_launch.py TIMEOUT 35)
  add_launch_test(test/test_dynamic_reference_tf_jump.py TIMEOUT 35)
  add_launch_test(test/test_emergency_stop_timeout.py TIMEOUT 30)
  add_launch_test(test/test_max_replan_fail_zero_launch.py TIMEOUT 30)
  add_launch_test(test/test_controller_disabled_stop.py TIMEOUT 15)
  add_launch_test(test/test_controller_heading_freeze.py TIMEOUT 25)

  # 可选：把 empty_3m 仿真烟测挂进 CTest（默认关闭，避免拖慢日常 colcon test）。
  if(ENABLE_SIM_TESTS)
    add_test(NAME sim_check_empty_3m
             COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/sim_check.sh
                     --scenario empty_3m)
    set_tests_properties(sim_check_empty_3m PROPERTIES
                         LABELS sim
                         TIMEOUT 600)
  endif()
endif()

ament_package()
