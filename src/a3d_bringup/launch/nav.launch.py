#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A3D 导航栈启动：FAST-LIO 的里程计 + 3D 点云 → 2D 栅格地图 → Nav2。

链路：
    FAST-LIO(已在跑)  /cloud_registered_body ──► pointcloud_to_laserscan ──► /scan
    FAST-LIO TF camera_init→body ──► (static) body→base_link
    slam_toolbox: /scan + odom(camera_init) ──► /map + TF map→camera_init
    nav2: /map + /scan ──► /cmd_vel

前提：雷达驱动 + FAST-LIO 已经起来：
    ros2 launch livox_ros_driver2 msg_MID360s_launch.py
    ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml rviz:=false
再：
    ros2 launch a3d_bringup nav.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg = get_package_share_directory('a3d_bringup')
    nav2_dir = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    start_nav2 = LaunchConfiguration('nav2')
    # 雷达相对底盘中心的安装位置（车身坐标 base_link 下）
    lx = LaunchConfiguration('lidar_x')
    ly = LaunchConfiguration('lidar_y')
    lz = LaunchConfiguration('lidar_z')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_composition', default_value='True'),
        DeclareLaunchArgument('nav2', default_value='false',
                              description='是否同时启动 Nav2（建议由 run_stack.sh 在 TF 就绪后再起）'),
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.0'),
    ]

    # FAST-LIO 的机体系 body → 机器人底盘中心 base_link
    tf_body_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_body_to_base_link',
        arguments=['--frame-id', 'body', '--child-frame-id', 'base_link',
                   '--x', lx, '--y', ly, '--z', lz],
        output='log',
    )

    # 3D 点云取一层 → 2D 扫描
    pc2scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        parameters=[os.path.join(pkg, 'config', 'pc2scan.yaml')],
        remappings=[('cloud_in', '/cloud_registered_body'),
                    ('scan', '/scan')],
        output='screen',
    )

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[os.path.join(pkg, 'config', 'slam_toolbox.yaml')],
        output='screen',
    )

    # 用自带的精简启动（5 个节点），不用官方 8 进程版本省 CPU
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'nav2_light.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
        }.items(),
        condition=IfCondition(start_nav2),
    )

    return LaunchDescription(args + [
        tf_body_base,
        pc2scan,
        slam,
        # 等 slam_toolbox 先发出 map→camera_init，Nav2 起来时 TF 就齐了
        TimerAction(period=4.0, actions=[nav2]),
    ])
