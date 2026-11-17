#!/usr/bin/env python3
"""Start the UGV simulation together with the A3D-E navigation node.

Examples:
    # default: angle-command mode (firmware-compatible, simulated lower)
    ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false
    # old continuous /cmd_vel path
    ros2 launch a3d_nav a3d_demo.launch.py drive_mode:=velocity
    # real lower controller over UART1 (no Gazebo command emulation)
    ros2 launch a3d_nav a3d_demo.launch.py drive_mode:=angle \
      lower_transport:=serial lower_port:=/dev/ttyUSB0 use_sim_time:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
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
            'odom_tf_topic': LaunchConfiguration('odom_topic'),
        }.items(),
    )

    angle_condition = IfCondition(PythonExpression([
        "'", LaunchConfiguration('drive_mode'), "' == 'angle'"]))
    sim_angle_condition = IfCondition(PythonExpression([
        "'", LaunchConfiguration('drive_mode'), "' == 'angle' and '",
        LaunchConfiguration('lower_transport'), "' == 'sim'"]))

    a3d = Node(
        package='a3d_nav',
        executable='a3d_e_node',
        name='a3d_e_node',
        output='screen',
        parameters=[
            os.path.join(a3d_share, 'config', 'a3d_params.yaml'),
            os.path.join(a3d_share, 'config', 'a3d_e_params.yaml'),
            {
                'escape_enabled': ParameterValue(
                    LaunchConfiguration('escape_enabled'), value_type=bool),
                'escape_selector': LaunchConfiguration('escape_selector'),
                'rear_point': ParameterValue(LaunchConfiguration('rear_point'),
                                             value_type=bool),
                'escape_csv': LaunchConfiguration('escape_csv'),
                'sa_seed': ParameterValue(LaunchConfiguration('sa_seed'),
                                          value_type=int),
                'phase_stop_deg': ParameterValue(
                    LaunchConfiguration('phase_stop_deg'), value_type=float),
                'goal_x': ParameterValue(LaunchConfiguration('goal_x'), value_type=float),
                'goal_y': ParameterValue(LaunchConfiguration('goal_y'), value_type=float),
                'v_max': ParameterValue(LaunchConfiguration('v_max'), value_type=float),
                'drive_mode': LaunchConfiguration('drive_mode'),
                'startup_spin': ParameterValue(LaunchConfiguration('startup_spin'),
                                               value_type=bool),
                'startup_spin_timeout': ParameterValue(
                    LaunchConfiguration('startup_spin_timeout'), value_type=float),
                'log_csv': LaunchConfiguration('log_csv'),
                'dump_npy': LaunchConfiguration('dump_npy'),
                'debug_dir': LaunchConfiguration('debug_dir'),
                'dump_every': ParameterValue(LaunchConfiguration('dump_every'),
                                             value_type=int),
                'dump_max': ParameterValue(LaunchConfiguration('dump_max'),
                                           value_type=int),
                'map_enabled': ParameterValue(LaunchConfiguration('map_enabled'),
                                              value_type=bool),
                'use_map_for_a3d': ParameterValue(LaunchConfiguration('use_map_for_a3d'),
                                                  value_type=bool),
                'dbscan_enabled': ParameterValue(LaunchConfiguration('dbscan_enabled'),
                                                 value_type=bool),
                'control_rate_hz': ParameterValue(
                    LaunchConfiguration('control_rate_hz'), value_type=float),
                'a3d_voxel': ParameterValue(
                    LaunchConfiguration('a3d_voxel'), value_type=float),
                'icp_mode': LaunchConfiguration('icp_mode'),
                'map_window': ParameterValue(LaunchConfiguration('map_window'),
                                             value_type=float),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'use_odom_twist': ParameterValue(
                    LaunchConfiguration('use_odom_twist'), value_type=bool),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool),
            },
        ],
    )

    lower_emulator = Node(
        package='a3d_nav',
        executable='lower_emulator',
        name='lower_emulator',
        output='screen',
        parameters=[{
            'forward_speed': ParameterValue(LaunchConfiguration('lower_speed'),
                                            value_type=float),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                           value_type=bool),
        }],
        condition=sim_angle_condition,
    )

    lower_bridge = Node(
        package='a3d_nav',
        executable='lower_bridge',
        name='lower_bridge',
        output='screen',
        parameters=[{
            'transport': LaunchConfiguration('lower_transport'),
            'port': LaunchConfiguration('lower_port'),
            'baud': ParameterValue(LaunchConfiguration('lower_baud'), value_type=int),
            'rate_hz': ParameterValue(LaunchConfiguration('lower_rate'), value_type=float),
            'turn_min_deg': ParameterValue(LaunchConfiguration('turn_min_deg'),
                                            value_type=float),
            'turn_max_deg': ParameterValue(LaunchConfiguration('turn_max_deg'),
                                            value_type=float),
            'forward_min_mm': ParameterValue(LaunchConfiguration('forward_min_mm'),
                                              value_type=float),
            'forward_max_mm': ParameterValue(LaunchConfiguration('forward_max_mm'),
                                              value_type=float),
            'wait_for_done': ParameterValue(LaunchConfiguration('wait_for_done'),
                                            value_type=bool),
            'control_mode': LaunchConfiguration('control_mode'),
            'startup_spin_deg': ParameterValue(
                LaunchConfiguration('startup_spin_deg'), value_type=float),
            'startup_spin_chunk_deg': ParameterValue(
                LaunchConfiguration('startup_spin_chunk_deg'), value_type=float),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                           value_type=bool),
        }],
        condition=angle_condition,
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
        DeclareLaunchArgument('v_max', default_value='0.28'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.65'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('odom_topic', default_value='/odom',
                              description='Odometry topic: /odom (track integration) or '
                                          '/odom_true (Gazebo ground truth).'),
        DeclareLaunchArgument('use_odom_twist', default_value='true',
                              description='Integrate the odom twist instead of using '
                                          'the odom pose directly.'),
        DeclareLaunchArgument('log_csv', default_value=os.path.expanduser('~/.ros/a3d_run.csv')),
        DeclareLaunchArgument('dump_npy', default_value=''),
        DeclareLaunchArgument('debug_dir', default_value=''),
        DeclareLaunchArgument('dump_every', default_value='60'),
        DeclareLaunchArgument('dump_max', default_value='4'),
        DeclareLaunchArgument('map_enabled', default_value='true'),
        DeclareLaunchArgument('use_map_for_a3d', default_value='true'),
        DeclareLaunchArgument('dbscan_enabled', default_value='true'),
        DeclareLaunchArgument('control_rate_hz', default_value='20.0'),
        DeclareLaunchArgument('a3d_voxel', default_value='0.20'),
        DeclareLaunchArgument('icp_mode', default_value='none'),
        DeclareLaunchArgument('map_window', default_value='40.0'),
        DeclareLaunchArgument('drive_mode', default_value='angle'),
        DeclareLaunchArgument('lower_transport', default_value='sim'),
        DeclareLaunchArgument('lower_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lower_baud', default_value='115200'),
        DeclareLaunchArgument('lower_speed', default_value='0.30'),
        DeclareLaunchArgument('lower_rate', default_value='30.0'),
        DeclareLaunchArgument('turn_min_deg', default_value='2.0'),
        DeclareLaunchArgument('turn_max_deg', default_value='6.0'),
        DeclareLaunchArgument('forward_min_mm', default_value='15.0'),
        DeclareLaunchArgument('forward_max_mm', default_value='50.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('wait_for_done', default_value='true'),
        DeclareLaunchArgument('control_mode', default_value='direct'),
        DeclareLaunchArgument('escape_enabled', default_value='true'),
        DeclareLaunchArgument('escape_selector', default_value='sa'),
        DeclareLaunchArgument('rear_point', default_value='true',
                              description='Use random rear-side point chain (V1.2); '
                                          'false = sector-only E2 ablation'),
        DeclareLaunchArgument('escape_csv', default_value=''),
        DeclareLaunchArgument('sa_seed', default_value='7',
                              description='A3D-E annealing/point-sampling seed.'),
        DeclareLaunchArgument('phase_stop_deg', default_value='30.0',
                              description='Escape-chain phase stop threshold [deg].'),
        DeclareLaunchArgument('startup_spin', default_value='false',
                              description='Lower-bridge action spin (L,90 x 4). '
                                          'Off by default: the 360 deg scan is '
                                          'now done by the node.'),
        DeclareLaunchArgument('startup_spin_deg', default_value='0.0',
                              description='Lower-bridge spin angle [deg]; 0 = off.'),
        DeclareLaunchArgument('startup_spin_chunk_deg', default_value='90.0'),
        DeclareLaunchArgument('startup_spin_timeout', default_value='60.0'),
        sim,
        a3d,
        lower_emulator,
        lower_bridge,
        rviz,
    ])
