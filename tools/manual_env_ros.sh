#!/usr/bin/env bash
# 统一 ROS 2 环境：日志写进工作区（/home/cat 只读），并限制 OpenMP 线程数省 CPU
export ROS_LOG_DIR=/home/cat/work_space_A3DE/.ros_log
export ROS_HOME=/home/cat/work_space_A3DE/.ros_home
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-2}
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"
source /opt/ros/humble/setup.bash
source /home/cat/ws_livox_ros2/install/setup.bash
[ -f /home/cat/work_space_A3DE/ws_lio/install/setup.bash ] && \
  source /home/cat/work_space_A3DE/ws_lio/install/setup.bash
