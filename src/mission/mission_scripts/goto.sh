#!/bin/bash
# 发一个目标点（场地坐标 field，单位 m）：goto.sh <x> <y>
# 高度不可指定：ego-planner 的手动目标固定飞 1 m（规划坐标）。要指定高度请用航点任务（MISSION=...）
source "$(dirname "$0")/env.sh"
[ $# -eq 2 ] || { echo "用法：goto.sh <x> <y>   （场地坐标，例如 goto.sh 4.5 4.5）"; exit 1; }
rostopic list 2>/dev/null | grep -q "^/goal_field$" || { echo "✗ 规划没在运行，先 start_all.sh"; exit 1; }
rostopic pub -1 /goal_field geometry_msgs/PoseStamped \
  "{header: {frame_id: field}, pose: {position: {x: $1, y: $2, z: 0.0}, orientation: {w: 1.0}}}" > /dev/null
echo "✓ 已发送目标 field($1, $2)"
