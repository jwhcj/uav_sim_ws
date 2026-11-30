#!/bin/bash
# 启动全部：start_sim.sh + ego-planner + px4ctrl
# 环境变量（都可不设）：
#   UAV_WORLD=field|boxes      场景（见 start_sim.sh）
#   RVIZ=false                 不开 RViz
#   MAX_VEL=1.0  MAX_ACC=6.0   ego-planner 最大速度 m/s / 最大加速度 m/s^2
#   FLY_Z_MIN=1.0 FLY_Z_MAX=1.4  规划高度带（Mid-360 离地高度，m；比赛限高 1.5 m）
#   MISSION=<航点文件.yaml>     航点任务模式（场地坐标）；不设 = 用 RViz 2D Nav Goal / goto.sh 手动给目标
DIR="$(dirname "$0")"
RVIZ_LATER=${RVIZ:-true}
RVIZ=false "$DIR/start_sim.sh" || exit 1   # RViz is opened by planning_control.launch (after ego-planner is up)
source "$DIR/env.sh"; source $UAV_LOG/takeoff_point.env
MISSION_ARG=""
if [ -n "$MISSION" ]; then
  [ -f "$MISSION" ] || { echo "✗ 航点文件不存在：$MISSION"; exit 1; }
  echo "航点任务（场地坐标 -> 规划坐标）："
  python3 $(rospack find uav_mission)/scripts/waypoints_to_ego.py "$MISSION" $UAV_LOG/mission_ego.yaml $TAKEOFF_X $TAKEOFF_Y $TAKEOFF_Z || exit 1
  MISSION_ARG=$UAV_LOG/mission_ego.yaml
fi
echo "[3/3] 启动 ego-planner + px4ctrl（max_vel=${MAX_VEL:-0.5} m/s, max_acc=${MAX_ACC:-6.0} m/s^2, 高度带 ${FLY_Z_MIN:-1.0}~${FLY_Z_MAX:-1.4} m）..."
nohup roslaunch uav_mission planning_control.launch max_vel:=${MAX_VEL:-0.5} max_acc:=${MAX_ACC:-6.0} \
  fly_z_min:=${FLY_Z_MIN:-1.0} fly_z_max:=${FLY_Z_MAX:-1.4} takeoff_z:=$TAKEOFF_Z mission:=$MISSION_ARG rviz:=$RVIZ_LATER > $UAV_LOG/ego_px4ctrl.log 2>&1 &
for ((i = 0; i < 60; i++)); do rostopic list 2>/dev/null | grep -q "^/px4ctrl/takeoff_land$" && break; sleep 1; done
if ((i >= 60)); then echo "✗ px4ctrl 没起来，看 $UAV_LOG/ego_px4ctrl.log"; exit 1; fi
if [ -n "$MISSION" ]; then
  echo "✓ 全部就绪（航点任务模式）。下一步：takeoff.sh，起飞到位约 2 秒后自动开始飞航点"
else
  echo "✓ 全部就绪。下一步：takeoff.sh 起飞，然后 RViz 里 2D Nav Goal 点目标，或 goto.sh x y"
fi
