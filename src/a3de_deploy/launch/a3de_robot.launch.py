#!/usr/bin/env python3
"""Bring up A3D-E on the real vehicle (no Gazebo, no simulator).

Nodes started:
  * a3d_e_node    the planner + escape layer (from a3d_nav)
  * lower_bridge  setpoint -> UART1 action protocol (transport=serial)
  * a3de_odom     command-level odometry: /a3d/motion_setpoint + /livox/imu
                  -> /odom  (see a3de_deploy/README.md section 9 for why, and
                  what to replace it with for long runs)

The Livox driver is NOT started here on purpose: install
``livox_ros_driver2`` and run it with ``xfer_format:=1`` (PointCloud2) before
or after this launch, or pass ``livox:=true`` if it is installed as a package
in this workspace.

Examples:
    ros2 launch a3de_deploy a3de_robot.launch.py goal_x:=8 goal_y:=0
    ros2 launch a3de_deploy a3de_robot.launch.py port:=/dev/a3de_lower \
        v_max:=0.24 log_csv:=$HOME/.ros/a3de/run.csv
    ros2 launch a3de_deploy a3de_robot.launch.py dry_run:=true   # no UART
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    deploy_share = get_package_share_directory('a3de_deploy')
    a3d_share = get_package_share_directory('a3d_nav')
    robot_yaml = os.path.join(deploy_share, 'config', 'robot.yaml')

    def a(name, default, kind=str, description=''):
        return DeclareLaunchArgument(name, default_value=default,
                                     description=description,
                                     # values are converted in the parameters dict
                                     )

    args = [
        a('goal_x', '8.0', float, 'goal x in the odom frame [m]'),
        a('goal_y', '0.0', float, 'goal y in the odom frame [m]'),
        a('port', '/dev/a3de_lower', str, 'UART1 device (udev symlink)'),
        a('baud', '115200', int),
        a('v_max', '0.26', float, 'cruise speed, must stay below ~0.29 m/s'),
        a('cloud_topic', '/livox/lidar', str,
          'PointCloud2 from livox_ros_driver2 (xfer_format:=1)'),
        a('log_csv', os.path.expanduser('~/.ros/a3de/run.csv'), str),
        a('dry_run', 'false', bool, 'start without the UART bridge'),
        a('odom', 'true', bool, 'start the command-level odometry relay'),
        a('startup_spin', 'false', bool,
          'lower-bridge action spin (L,90x4); the node-level scan replaces it'),
        a('scan', 'true', bool, '360 deg scan before navigation and escapes'),
        a('control_mode', 'direct', str,
          'direct = V,<l>,<r> track rps (needs the newer firmware); '
          'actions = F/B/L/R small steps (works on the stock firmware)'),
    ]

    a3d = Node(
        package='a3d_nav',
        executable='a3d_e_node',
        name='a3d_e_node',
        output='screen',
        parameters=[
            os.path.join(a3d_share, 'config', 'a3d_params.yaml'),
            os.path.join(a3d_share, 'config', 'a3d_e_params.yaml'),
            robot_yaml,
            {
                'goal_x': ParameterValue(LaunchConfiguration('goal_x'), value_type=float),
                'goal_y': ParameterValue(LaunchConfiguration('goal_y'), value_type=float),
                'v_max': ParameterValue(LaunchConfiguration('v_max'), value_type=float),
                'cloud_topic': LaunchConfiguration('cloud_topic'),
                'log_csv': LaunchConfiguration('log_csv'),
                'use_sim_time': False,
                'startup_spin': ParameterValue(LaunchConfiguration('startup_spin'),
                                               value_type=bool),
                'scan_enabled': ParameterValue(LaunchConfiguration('scan'), value_type=bool),
            },
        ],
    )

    bridge = Node(
        package='a3d_nav',
        executable='lower_bridge',
        name='lower_bridge',
        output='screen',
        parameters=[{
            'transport': 'serial',
            'port': LaunchConfiguration('port'),
            'baud': ParameterValue(LaunchConfiguration('baud'), value_type=int),
            'control_mode': LaunchConfiguration('control_mode'),
            'use_sim_time': False,
            'startup_spin_deg': 0.0,
        }],
        condition=UnlessCondition(LaunchConfiguration('dry_run')),
    )

    odom = Node(
        package='a3de_deploy',
        executable='a3de_odom',
        name='a3de_odom',
        output='screen',
        parameters=[robot_yaml, {'use_sim_time': False}],
        condition=IfCondition(LaunchConfiguration('odom')),
    )

    return LaunchDescription(args + [a3d, bridge, odom])
