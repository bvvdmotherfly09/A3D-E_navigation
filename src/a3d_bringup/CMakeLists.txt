cmake_minimum_required(VERSION 3.8)
project(a3d_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/cmd_vel_uart.py scripts/explore_return.py scripts/save_cloud.py scripts/livox_bridge_tx.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
