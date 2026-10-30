#!/usr/bin/env python3
"""Start the UGV simulation together with the A3D navigation node.

Examples:
    ros2 launch a3d_nav a3d_demo.launch.py
    ros2 launch a3d_nav a3d_demo.launch.py headless:=true goal_x:=25 goal_y:=5
    ros2 launch a3d_nav a3d_demo.launch.py world:=a3d_course.sdf
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    a3d_share = get_package_share_directory('a3d_nav')
    gazebo_share = get_package_share_directory('ugv_gazebo')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'headless': LaunchConfiguration('headless'),
            'rviz': 'false',
            'spawn_x': LaunchConfiguration('spawn_x'),
            'spawn_y': LaunchConfiguration('spawn_y'),
            'spawn_z': LaunchConfiguration('spawn_z'),
            'spawn_yaw': LaunchConfiguration('spawn_yaw'),
        }.items(),
    )

    a3d = Node(
        package='a3d_nav',
        executable='a3d_node',
        name='a3d_node',
        output='screen',
        parameters=[
            os.path.join(a3d_share, 'config', 'a3d_params.yaml'),
            {
                'goal_x': ParameterValue(LaunchConfiguration('goal_x'), value_type=float),
                'goal_y': ParameterValue(LaunchConfiguration('goal_y'), value_type=float),
                'v_max': ParameterValue(LaunchConfiguration('v_max'), value_type=float),
                'log_csv': LaunchConfiguration('log_csv'),
                'dump_npy': LaunchConfiguration('dump_npy'),
                'debug_dir': LaunchConfiguration('debug_dir'),
                'dump_every': ParameterValue(LaunchConfiguration('dump_every'),
                                             value_type=int),
                'map_enabled': ParameterValue(LaunchConfiguration('map_enabled'),
                                              value_type=bool),
                'use_map_for_a3d': ParameterValue(LaunchConfiguration('use_map_for_a3d'),
                                                  value_type=bool),
                'dbscan_enabled': ParameterValue(LaunchConfiguration('dbscan_enabled'),
                                                 value_type=bool),
                'icp_mode': LaunchConfiguration('icp_mode'),
                'map_window': ParameterValue(LaunchConfiguration('map_window'),
                                             value_type=float),
                'use_sim_time': True,
            },
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', os.path.join(a3d_share, 'config', 'a3d.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='a3d_course.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('goal_x', default_value='22.0'),
        DeclareLaunchArgument('goal_y', default_value='0.0'),
        DeclareLaunchArgument('v_max', default_value='0.7'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='2.6'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('log_csv', default_value=os.path.expanduser('~/.ros/a3d_run.csv')),
        DeclareLaunchArgument('dump_npy', default_value=''),
        DeclareLaunchArgument('debug_dir', default_value=''),
        DeclareLaunchArgument('dump_every', default_value='60'),
        DeclareLaunchArgument('map_enabled', default_value='true'),
        DeclareLaunchArgument('use_map_for_a3d', default_value='true'),
        DeclareLaunchArgument('dbscan_enabled', default_value='true'),
        DeclareLaunchArgument('icp_mode', default_value='none'),
        DeclareLaunchArgument('map_window', default_value='20.0'),
        sim,
        a3d,
        rviz,
    ])
