#!/bin/bash
# 一键降落：px4ctrl 原地降落，落地后自动上锁(disarm)
# 注意：px4ctrl 只在「悬停」状态接受降落；正在飞向目标时会拒绝，本脚本会每 3 秒重发一次，
#      等当前这段轨迹飞完（到达目标、回到悬停）后自动开始降落。要立刻降落请用 QGC 切 Land。
source "$(dirname "$0")/env.sh"
rostopic list 2>/dev/null | grep -q "^/px4ctrl/takeoff_land$" || { echo "✗ px4ctrl 没在运行"; exit 1; }
# 上锁判断要同时看 connected：MAVROS 偶尔心跳超时断连零点几秒，断连期间 armed 也报 False（实测过一次，飞机还在空中）
disarmed() { local s; s=$(rostopic echo -n1 /mavros/state); grep -q "connected: True" <<< "$s" && grep -q "armed: False" <<< "$s"; }
disarmed && { echo "✓ 飞机本来就是上锁状态（在地面）"; exit 0; }
n0=$(grep -c "Reject AUTO_LAND" $UAV_LOG/ego_px4ctrl.log); told=0
echo "发送降落指令 ..."
for ((i = 0; i < 40; i++)); do
  rostopic pub -1 /px4ctrl/takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 2" > /dev/null   # 本身约 3 秒
  disarmed && { echo "✓ 已落地并上锁"; exit 0; }
  if ((!told)) && (( $(grep -c "Reject AUTO_LAND" $UAV_LOG/ego_px4ctrl.log) > n0 )); then
    echo "  飞机正在飞向目标，px4ctrl 要等这段轨迹飞完回到悬停才接受降落，继续等待 ..."; told=1
  fi
done
echo "✗ 约 2 分钟内没有上锁，看 $UAV_LOG/ego_px4ctrl.log；紧急情况可在 QGC 里切 Land 模式"
exit 1
