#!/bin/bash
# 一键起飞：让 px4ctrl 自动 切OFFBOARD -> 解锁 -> 爬升到 1 m 悬停（需要先 start_all.sh）
source "$(dirname "$0")/env.sh"
rostopic list 2>/dev/null | grep -q "^/px4ctrl/takeoff_land$" || { echo "✗ px4ctrl 没在运行，先执行 start_all.sh"; exit 1; }
if rostopic echo -n1 /mavros/state | grep -q "armed: True"; then echo "✗ 飞机已经解锁/在空中，不需要再起飞"; exit 1; fi
z0=$(rostopic echo -n1 /Odometry/pose/pose/position/z | head -1)
echo "发送起飞指令 ... (电机先怠速约 3 秒，然后爬升)"
rostopic pub -1 /px4ctrl/takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 1" > /dev/null
for ((i = 0; i < 40; i++)); do
  sleep 1
  z=$(rostopic echo -n1 /Odometry/pose/pose/position/z | head -1)
  if awk -v z="$z" -v z0="$z0" 'BEGIN{exit !(z - z0 > 0.9)}'; then
    if [ "$(rosparam get /drone_0_ego_planner_node/fsm/flight_type 2>/dev/null)" = "2" ]; then
      echo "✓ 已起飞并悬停（规划坐标 z=$(printf %.2f $z) m）。航点任务约 2 秒后自动开始，飞完会停在最后一个航点上空，然后执行 land.sh"
    else
      echo "✓ 已起飞并悬停（规划坐标 z=$(printf %.2f $z) m）。现在可以在 RViz 里用 2D Nav Goal 点目标，或 goto.sh x y"
    fi
    exit 0
  fi
done
echo "✗ 40 秒内没有爬升到位。px4ctrl 的提示："
sed "s/\x1b\[[0-9;]*m//g" $UAV_LOG/ego_px4ctrl.log | grep -E "px4ctrl|Reject" | tail -5
exit 1
