cmake_minimum_required(VERSION 3.8)
project(a3d_bringup)

find_package(ament_cmake REQUIRED)

# 注意：config/ 与 launch/ 已随 Nav2 / slam_toolbox / 2D 建图一起删空。
# 空目录 git 不跟踪，全新 clone 后不存在，所以这里不能再 install(DIRECTORY ...)，
# 否则 colcon 会在安装阶段报 "DIRECTORY does not exist"。
#
# explore_return.py 也已删除：本项目只做"目标点导航"，不做自主探索。

install(PROGRAMS scripts/cmd_vel_uart.py scripts/save_cloud.py scripts/livox_bridge_tx.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
