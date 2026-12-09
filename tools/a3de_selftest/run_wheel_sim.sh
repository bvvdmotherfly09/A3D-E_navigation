#!/usr/bin/env bash
# 编码器里程计闭环自检（不需要雷达/底盘/真编码器）
#
#   lower_emulator（按固件格式回 TELEM）+ lower_bridge（transport=sim，T 轮询）
#   + a3d_odom（use_wheel=true），发 v=0.2 m/s 跑几秒，看 /a3d/body_odom 走多远。
#
#   用法：./run_wheel_sim.sh [seconds]
set +u
SELF="$(cd "$(dirname "$0")" && pwd)"
SECS=${1:-4}
WS=${WS:-/home/cat/work_space_A3DE/host_stack}
ETC=/tmp/a3de_wheel; rm -rf $ETC; mkdir -p $ETC

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=$ETC/roslog ROS_HOME=$ETC/roshome
mkdir -p $ROS_LOG_DIR $ROS_HOME

EMU=""; BR=""; OD=""
cleanup() {
  for p in $EMU $BR $OD; do kill $p 2>/dev/null; done
  sleep 1
  pkill -f "a3d_nav/lib/a3d_nav/lower_emulato[r]" 2>/dev/null
  pkill -f "a3d_nav/lib/a3d_nav/lower_bridg[e]" 2>/dev/null
  pkill -f "a3d_nav/lib/a3d_nav/a3d_odo[m]" 2>/dev/null
}
trap cleanup EXIT INT TERM

ros2 run a3d_nav lower_emulator --ros-args \
  -p transport:=sim > $ETC/emulator.log 2>&1 &
EMU=$!
sleep 2
# startup_spin_deg:=0 —— 自转交给 a3d_e_node 的 scan，这里只验编码器
ros2 run a3d_nav lower_bridge --ros-args \
  -p transport:=sim -p control_mode:=direct -p startup_spin_deg:=0.0 \
  -p wheel_enabled:=true -p wheel_source:=rps -p wheel_poll_hz:=10.0 \
  -p wheel_topic:=/a3d/odom_cmd \
  > $ETC/bridge.log 2>&1 &
BR=$!
ros2 run a3d_nav a3d_odom --ros-args \
  -p use_wheel:=true -p wheel_topic:=/a3d/odom_cmd \
  -p odom_topic:=/a3d/body_odom -p publish_tf:=false \
  > $ETC/odom.log 2>&1 &
OD=$!
sleep 3

python3 "$SELF/probe_wheel_sim.py" "$SECS"
RC=$?

echo "== bridge 的 wheel odom 日志 =="
grep "wheel odom:" $ETC/bridge.log | tail -2
echo "== 日志在 $ETC =="
exit $RC
