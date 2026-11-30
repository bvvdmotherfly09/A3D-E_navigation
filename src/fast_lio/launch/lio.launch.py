#!/usr/bin/env python3
"""Standalone FAST-LIO2 node for the A3DE UGV.

Normally started by a3d_demo.launch.py / a3d_e_demo.launch.py; this launch file
is for running the LIO alone (bag replay, odometry checks).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('fast_lio')
    config = LaunchConfiguration('config_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=os.path.join(share, 'config', 'lio_sim.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='fast_lio',
            executable='fastlio_mapping',
            name='fast_lio',
            output='screen',
            parameters=[
                config,
                {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            ],
        ),
    ])
