# config/sim_robots —— 仿真专用机型档案

真机档案在 config/robots/<机型>.yaml，只含规划器/控制器/真机话题。
本目录只放仿真需要、真机不需要的内容：

- robot：描述包、模型文件、xacro 参数、根节点（robot_state_publisher 用）
- gazebo：Gazebo world / bridge / controller 资产（仅 Go2）
- quadruped_kinematic_sim：假机器人速度上限
- quadruped_gait_publisher：Go2-W 的轮关节名与轮半径
- pcl_render_node：传感器安装位姿（可选）
- rviz：模型查看的 RViz 配置（可选）

run_sim.launch.py / robot_view.launch.py / robot_gazebo.launch.py 会同时读取：

  config/robots/<机型>.yaml       # 真机参数 + robot_topics
  config/sim_robots/<机型>.yaml   # 模型 / Gazebo / 仿真节点
  config/sim_common.yaml          # 仿真节点通用默认
