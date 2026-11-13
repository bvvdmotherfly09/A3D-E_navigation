#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""精简版 Nav2 启动：只跑导航真正需要的 5 个节点。

相比官方 nav2_bringup/navigation_launch.py 的 8 个进程，砍掉了：
  smoother_server / waypoint_follower / velocity_smoother
（当前配置用不到，省 CPU 与内存，避免 RK3588 过热）

启动：controller_server, planner_server, behavior_server, bt_navigator + lifecycle_manager
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg = get_package_share_directory('a3d_bringup')
    params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
    ]

    common = {'parameters': [params, {'use_sim_time': use_sim_time}],
              'output': 'screen'}

    controller = Node(package='nav2_controller', executable='controller_server',
                      name='controller_server', **common)
    planner = Node(package='nav2_planner', executable='planner_server',
                   name='planner_server', **common)
    behavior = Node(package='nav2_behaviors', executable='behavior_server',
                    name='behavior_server', **common)
    bt = Node(package='nav2_bt_navigator', executable='bt_navigator',
              name='bt_navigator', **common)
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'autostart': autostart,
                     'bond_timeout': 0.0,
                     'node_names': ['controller_server', 'planner_server',
                                    'behavior_server', 'bt_navigator']}])

    return LaunchDescription(args + [controller, planner, behavior, bt, lifecycle])
