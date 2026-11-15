#!/usr/bin/env python3
"""Bring up the tracked UGV simulation in Gazebo (gz-sim).

Starts: gz sim -> robot_state_publisher -> ros_gz_bridge -> model spawn ->
odometry TF relay (-> optional RViz).

Examples:
    ros2 launch ugv_gazebo sim.launch.py
    ros2 launch ugv_gazebo sim.launch.py headless:=true
    ros2 launch ugv_gazebo sim.launch.py world:=terrain.sdf spawn_z:=0.65 rviz:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ('1', 'true', 'yes', 'on')


def _setup(context):
    description_share = get_package_share_directory('ugv_description')
    gazebo_share = get_package_share_directory('ugv_gazebo')

    urdf_path = os.path.join(description_share, 'urdf', 'ugv.urdf.xacro')
    bridge_config = os.path.join(gazebo_share, 'config', 'ugv_bridge.yaml')
    rviz_config = os.path.join(description_share, 'rviz', 'ugv.rviz')

    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(gazebo_share, 'worlds', world)
    if not world.endswith('.sdf'):
        world += '.sdf'

    headless = _as_bool(context, 'headless')
    verbose = LaunchConfiguration('verbose').perform(context)
    spawn_x = LaunchConfiguration('spawn_x').perform(context)
    spawn_y = LaunchConfiguration('spawn_y').perform(context)
    spawn_z = LaunchConfiguration('spawn_z').perform(context)
    spawn_yaw = LaunchConfiguration('spawn_yaw').perform(context)

    # Let Gazebo find this package's worlds/models and the robot description.
    existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    resource_path = os.pathsep.join(
        p for p in [
            os.path.join(gazebo_share, 'worlds'),
            os.path.join(gazebo_share, 'models'),
            description_share,
            existing,
        ] if p
    )

    gz_cmd = ['gz', 'sim']
    if headless:
        # Server only, no GUI.  Do NOT add --headless-rendering here: on this
        # VM's Ogre2/EGL stack that path fails with "OpenGL 3.3 is not
        # supported".  The server can still create the off-screen sensor
        # context through the existing X/GLX display.
        gz_cmd += ['-s']
    gz_cmd += ['-r', '-v', verbose, world]

    gz_sim = ExecuteProcess(cmd=gz_cmd, output='screen')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(
                Command([
                    'xacro ', urdf_path,
                    ' lidar_z:=', LaunchConfiguration('lidar_z'),
                    ' lidar_pitch:=', LaunchConfiguration('lidar_pitch'),
                ]),
                value_type=str),
            'use_sim_time': True,
        }],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        # Use -flag=value form so negative coordinates are not parsed as flags.
        arguments=[
            '-name=ugv',
            '-topic=robot_description',
            f'-x={spawn_x}', f'-y={spawn_y}', f'-z={spawn_z}',
            f'-Y={spawn_yaw}',
        ],
    )

    livox_clean = Node(
        package='livox_mid360_sim',
        executable='livox_clean',
        output='screen',
        parameters=[{
            'input_topic': '/livox/lidar/points_raw',
            'output_topic': '/livox/lidar/points',
            'min_range': 0.3,
            'max_range': 40.0,
            'frame_id': 'livox_frame',
            'use_sim_time': True,
        }],
    )

    odom_tf = Node(
        package='ugv_gazebo',
        executable='odom_tf.py',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_topic': LaunchConfiguration('odom_tf_topic'),
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        gz_sim,
        robot_state_publisher,
        bridge,
        livox_clean,
        odom_tf,
        TimerAction(period=10.0, actions=[spawn]),
        rviz,
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='terrain.sdf',
                              description='World file (name in ugv_gazebo/worlds or absolute path).'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo server only (no GUI), off-screen rendering.'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Also start RViz2 with the UGV config.'),
        DeclareLaunchArgument('verbose', default_value='3',
                              description='Gazebo console verbosity (0-4).'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.65',
                              description='Spawn height; terrain near the origin is ~1.96 m.'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.105',
                              description='Lidar height above base_link [m].'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0872665',
                              description='Lidar pitch [rad]; negative = tilted down.'),
        DeclareLaunchArgument('odom_tf_topic', default_value='/odom',
                              description='Odometry topic used for the odom->base_link TF.'),
        OpaqueFunction(function=_setup),
    ])
