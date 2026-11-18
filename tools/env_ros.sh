#!/usr/bin/env bash
# 统一 ROS 2 环境：日志写进工作区（/home/cat 只读），并限制 OpenMP 线程数省 CPU
export ROS_LOG_DIR=/home/cat/work_space_A3DE/.ros_log
export ROS_HOME=/home/cat/work_space_A3DE/.ros_home
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-2}

# 只在回环上跑 DDS —— 这个板子上必须开，否则 /livox/lidar 谁都收不到。
# 原因：eth0 是 192.168.1.5/32（接雷达），wlan0 又常常是 192.168.1.x/24（连路由器），
# 两个网卡同一网段、外加雷达 3 MB/s 的 UDP 流，Fast DDS 挑错 locator 后
# 消息就静默丢失：ros2 topic list 能看到话题和发布者，但 echo / 订阅者永远收不到。
# 板子上所有 ROS 节点本来就在同一台机器，PC 端用的是裸 TCP（不走 DDS），
# 所以 localhost-only 不影响 PC 监视器。
#
# 注意：必须无条件强制 =1。环境里可能已经带着 ROS_LOCALHOST_ONLY=0
# （本轮实机就是 0），用 ${VAR:-1} 的写法会被那个 0 覆盖掉，等于没改。
# 真要跨机器用 DDS（比如 PC 上开 rviz）时，显式覆盖：
#   A3D_ALLOW_NETWORK_DDS=1 source env_ros.sh
if [ "${A3D_ALLOW_NETWORK_DDS:-0}" = "1" ]; then
  export ROS_LOCALHOST_ONLY=0
else
  export ROS_LOCALHOST_ONLY=1
fi
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"
source /opt/ros/humble/setup.bash
source /home/cat/ws_livox_ros2/install/setup.bash
[ -f /home/cat/work_space_A3DE/ws_lio/install/setup.bash ] && \
  source /home/cat/work_space_A3DE/ws_lio/install/setup.bash
[ -f /home/cat/work_space_A3DE/a3de_host/install/setup.bash ] && \
  source /home/cat/work_space_A3DE/a3de_host/install/setup.bash   # A3D 导航
