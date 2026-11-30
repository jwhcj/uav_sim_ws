#!/bin/bash
# 停止全部：RViz / roslaunch / Gazebo / PX4
pkill -9 -f "rviz"   # 先强杀 RViz，避免它退出时把界面状态写回 .rviz 配置文件
pkill -INT -f "roslaunch"; sleep 5
pkill -9 -f "gzserver|gzclient|px4_sitl_default/bin/px4|mavros_node|odom_to_vision_pose|goal_relay|bspline_to_path"; sleep 1
# roslaunch 退出后 FAST_LIO、ego-planner、traj_server、px4ctrl、静态 TF 等节点会残留（被 init 收养，每轮约 0.7 GB，
# 2026-11-30 连跑几十轮把宿主机内存耗尽）→ 强杀所有 roslaunch 起的节点（命令行都带 __name:=）
pkill -9 -f "[_]_name:="; sleep 1
if pgrep -f "gzserver|gzclient|px4_sitl_default/bin/px4|roslaunch|rosmaster|rviz|[_]_name:=" > /dev/null; then
  echo "仍有残留进程："; pgrep -af "gzserver|gzclient|px4_sitl_default/bin/px4|roslaunch|rosmaster|rviz|[_]_name:="
else
  echo "✓ 全部已停止"
fi
