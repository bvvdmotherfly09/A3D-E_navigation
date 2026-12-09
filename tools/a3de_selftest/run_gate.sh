#!/usr/bin/env bash
# 安全门控自检（不需要雷达/底盘/LIO/遥测真值，全靠合成指令）
#
#   用法：WS=~/work_space_A3DE/host_stack bash tools/a3de_selftest/run_gate.sh
#
# 起一个 a3d_pc_telemetry，灌合成的 /a3d/status_raw + /a3d/motion_setpoint_raw
# + ENU 位姿（V3 = /a3d/odometry；V2 用 A3DE_POSE_TOPIC=/lio/odometry），
# 验证四条门控规则：
#   无目标→零速 / 有目标→透传 / 停机闩锁→零速 / 解除→恢复
set +u
WS=${WS:-$HOME/work_space_A3DE/host_stack}
HERE="$(cd "$(dirname "$0")" && pwd)"
ETC=/tmp/a3de_gate
if pgrep -x a3d_pc_telemetry >/dev/null; then
  echo "✘ 已有 a3d_pc_telemetry 在跑（车上的部署？）——先 ./run_a3de.sh --stop" >&2
  exit 3
fi
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=$ETC/roslog ROS_HOME=$ETC/roshome
rm -rf $ETC; mkdir -p $ROS_LOG_DIR $ROS_HOME

ros2 run a3d_board_io a3d_pc_telemetry --ros-args \
  -p estop_file:=$ETC/.estop > $ETC/telemetry.log 2>&1 &
TEL=$!
sleep 3
python3 "$HERE/test_safety_gate.py"
RC=$?
# 注意：`ros2 run` 只是一个壳，kill 它不会带走真正的节点进程 —— 必须按进程名清。
# 方括号技巧：避免这条 pkill 命令把自己（命令行里含同名字符串）也匹配上。
pkill -f "a3d_pc_telemetr[y]" 2>/dev/null
kill $TEL 2>/dev/null
sleep 1
if pgrep -f "a3d_pc_telemetr[y]" >/dev/null; then
  echo "✘ 残留 a3d_pc_telemetry 未能清理，会污染后续测试" >&2
  exit 4
fi
exit $RC
