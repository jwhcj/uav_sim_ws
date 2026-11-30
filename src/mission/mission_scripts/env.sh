# source 本文件即可得到完整环境：ROS Noetic + 工作空间 + PX4 Gazebo 路径 + 本项目模型路径
source /opt/ros/noetic/setup.bash
source /root/uav_sim_ws/devel/setup.bash
export PX4_DIR=/opt/PX4-Autopilot
source $PX4_DIR/Tools/setup_gazebo.bash $PX4_DIR $PX4_DIR/build/px4_sitl_default > /dev/null
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$PX4_DIR:$PX4_DIR/Tools/sitl_gazebo
export SIM_PKG=/root/uav_sim_ws/src/simulation/mid360_drone_350
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:$SIM_PKG/models
export UAV_LOG=/root/uav_sim_ws/logs
export DISABLE_ROS1_EOL_WARNINGS=1   # 关掉 RViz 的 ROS1 停止维护弹窗
