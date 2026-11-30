#!/bin/bash
# TZ = Mid-360 离地高度（飞机停在地面时）= field->world 的 z 偏移
# 启动：PX4 SITL + Gazebo + MAVROS + FAST_LIO + 位姿转发 + 坐标系 + RViz
# 环境变量：
#   UAV_WORLD=field（默认，比赛场地，起飞点 (0.5,0.5)） | boxes（4 个方块的测试场景，起飞点 (0,0)）
#   RVIZ=false   不开 RViz
source "$(dirname "$0")/env.sh"
wait_for() {  # wait_for <说明> <超时秒> <命令...>
  local what=$1 t=$2; shift 2
  for ((i = 0; i < t; i++)); do "$@" > /dev/null 2>&1 && return 0; sleep 1; done
  echo "✗ 等待超时：$what（看日志 $UAV_LOG/）"; exit 1
}
case "${UAV_WORLD:-field}" in  # UAV_WORLD_FILE=<路径> 可覆盖场景文件（起飞点仍按 UAV_WORLD）
  field) WORLD_FILE=$SIM_PKG/worlds/competition_field.world; TX=0.5; TY=0.5; TZ=0.12; SZ=0 ;;  # 7" model: Mid-360 0.12 m above ground (measured)
  boxes) WORLD_FILE=$SIM_PKG/worlds/mid360_boxes.world;      TX=0.0; TY=0.0; TZ=0.17; SZ=0.1 ;;  # asphalt layer: sits 5 cm higher
  # SZ = spawn height: the asphalt is a 0.1 m box centred at z=0; spawned at 0 the 8 cm collision box is buried in it and gets pushed down
  *) echo "✗ UAV_WORLD 只能是 field 或 boxes"; exit 1 ;;
esac
WORLD_FILE=${UAV_WORLD_FILE:-$WORLD_FILE}
if pgrep -f "gzserver" > /dev/null; then echo "✗ 仿真已经在运行，先执行 stop_all.sh"; exit 1; fi
echo "TAKEOFF_X=$TX TAKEOFF_Y=$TY TAKEOFF_Z=$TZ" > $UAV_LOG/takeoff_point.env   # 给 goto/航点换算用

echo "[1/2] 启动 PX4 SITL + Gazebo + MAVROS（场景 ${UAV_WORLD:-field}，起飞点 ($TX, $TY)）..."
nohup roslaunch px4 mavros_posix_sitl.launch interactive:=false vehicle:=mid360_drone_350 x:=$TX y:=$TY z:=$SZ \
  sdf:=$SIM_PKG/models/mid360_drone_350/mid360_drone_350.sdf world:=$WORLD_FILE > $UAV_LOG/sitl.log 2>&1 &
wait_for "MAVROS 连上 PX4" 120 bash -c 'rostopic echo -n1 /mavros/state | grep -q "connected: True"'
wait_for "雷达 /livox/lidar 出数据" 60 rostopic echo -n1 --noarr /livox/lidar
echo "    ✓ PX4 已连接，雷达有数据"

echo "[2/2] 启动 FAST_LIO + 位姿转发 + RViz ..."
nohup roslaunch uav_mission localization.launch takeoff_x:=$TX takeoff_y:=$TY takeoff_z:=$TZ rviz:=${RVIZ:-true} > $UAV_LOG/localization.log 2>&1 &
wait_for "FAST_LIO 输出 /Odometry" 60 rostopic echo -n1 /Odometry
wait_for "/mavros/vision_pose/pose 有数据" 30 rostopic echo -n1 /mavros/vision_pose/pose
echo "✓ 仿真 + 定位链路已就绪"
