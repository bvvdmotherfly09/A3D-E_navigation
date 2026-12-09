#!/usr/bin/env bash
# 编码器里程计**实机**自检（架空台上：轮子空转，不需场地/GNSS）
#
#   lower_bridge（transport=serial, /dev/ttyACM0, T 轮询）
#   + a3d_odom（use_wheel=true）→ /a3d/body_odom
#   探针发 v=0.2 m/s 跑几秒，看 /a3d/odom_cmd 的样本数与 /a3d/body_odom 的位移。
#
#   判据：TELEM 样本率 ≈ whell_poll_hz（撞车丢包应 <20%）；位移符号为正、量级≈v*t
#
#   用法：./run_wheel_hw.sh [seconds] [rps]
#   ⚠ 会把履带转起来（架空台上安全）。
set +u
SELF="$(cd "$(dirname "$0")" && pwd)"
SECS=${1:-4}
PORT=${A3D_LOWER_PORT:-/dev/ttyACM0}
WS=${WS:-/home/cat/work_space_A3DE/host_stack}
ETC=/tmp/a3de_wheel_hw; rm -rf $ETC; mkdir -p $ETC

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=$ETC/roslog ROS_HOME=$ETC/roshome
mkdir -p $ROS_LOG_DIR $ROS_HOME

BR=""; OD=""
cleanup() {
  for p in $BR $OD; do kill $p 2>/dev/null; done
  sleep 1
  pkill -f "a3d_nav/lib/a3d_nav/lower_bridg[e]" 2>/dev/null
  pkill -f "a3d_nav/lib/a3d_nav/a3d_odo[m]" 2>/dev/null
}
trap cleanup EXIT INT TERM

ros2 run a3d_nav lower_bridge --ros-args \
  -p transport:=serial -p port:=$PORT -p baud:=115200 \
  -p control_mode:=direct -p startup_spin_deg:=0.0 \
  -p wheel_enabled:=true -p wheel_source:=rps -p wheel_poll_hz:=10.0 \
  -p wheel_topic:=/a3d/odom_cmd > $ETC/bridge.log 2>&1 &
BR=$!
ros2 run a3d_nav a3d_odom --ros-args \
  -p use_wheel:=true -p wheel_topic:=/a3d/odom_cmd \
  -p odom_topic:=/a3d/body_odom -p publish_tf:=false > $ETC/odom.log 2>&1 &
OD=$!
sleep 4

python3 "$SELF/probe_wheel_sim.py" "$SECS"
RC=$?

echo "== bridge 日志 =="
grep -E "encoder telemetry|wheel odom:|ready|READY" $ETC/bridge.log | tail -4
echo "== TELEM 样本率检查 =="
grep -c "wheel odom:" $ETC/bridge.log >/dev/null 2>&1
echo "== 日志在 $ETC =="
exit $RC
