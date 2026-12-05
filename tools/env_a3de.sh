#!/usr/bin/env bash
# A3DE（Host_Computer 整套：FAST-LIO2 + A3D-E）的运行时环境
#
# 与 env_ros.sh 的区别：env_ros.sh 给"板上老链路"用（source ws_lio / a3de_host，
# 里面有 a3d_nav、fast_lio 两个同名包）；本脚本只给 host_stack 用，
# **故意不 source ws_lio / a3de_host**，避免同名包互相遮蔽。
#
#   source ./env_a3de.sh
set +u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export ROS_LOG_DIR="$HERE/.ros_log"
export ROS_HOME="$HERE/.ros_home"
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-2}
export OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-1}
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"

# 和 env_ros.sh 同样的理由：eth0=192.168.1.5/32 与 wlan0 常在同一网段，
# 叠加雷达 3 MB/s UDP 会让 Fast DDS 挑错 locator 静默丢包。
if [ "${A3D_ALLOW_NETWORK_DDS:-0}" = "1" ]; then
  export ROS_LOCALHOST_ONLY=0
else
  export ROS_LOCALHOST_ONLY=1
fi

# 干净起点：交互式 shell 里可能已经 source 过 env_ros.sh（把 a3de_host/ws_lio
# 里的 a3d_nav、fast_lio 塞进了 AMENT_PREFIX_PATH），不清掉会遮蔽本工作区。
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH

source /opt/ros/humble/setup.bash
[ -f /home/cat/ws_livox_ros2/install/setup.bash ] && \
  source /home/cat/ws_livox_ros2/install/setup.bash
if [ -f "$HERE/host_stack/install/setup.bash" ]; then
  source "$HERE/host_stack/install/setup.bash"
else
  printf '\033[33m!\033[0m 还没有 %s/host_stack/install（先跑 ./setup_host_stack.sh 编译）\n' "$HERE" >&2
fi
