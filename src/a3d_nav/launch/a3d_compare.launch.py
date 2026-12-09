#!/usr/bin/env python3
"""Unified V1.5-source vs V2-source comparison launch.

One A3D/A3D-E planner, two low-level sources selected by ``source``:

  source:=localmap_v15   V1.5 LocalMap + /odom + IMU (odom frame)
  source:=fastlio_m2     FAST-LIO2 + M1->M2 + ENU (enu frame)

The simulation, lower emulator/bridge, goal tolerance (1 m), GNSS noise
(1 m), control rate (16 Hz), scan (off) and mission layer (off) are identical.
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


def _is(source_value: str):
    return IfCondition(PythonExpression([
        "'", LaunchConfiguration('source'), "' == '", source_value, "'"]))


def generate_launch_description() -> LaunchDescription:
    a3d_share = get_package_share_directory('a3d_nav')
    gazebo_share = get_package_share_directory('ugv_gazebo')
    lio_share = get_package_share_directory('fast_lio')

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
            # V2 FAST-LIO owns map->lio_body->base_link; V1.5 has no LIO, so
            # the sim's odom->base_link TF is the only one.
            'publish_odom_tf': PythonExpression([
                "'true' if '", LaunchConfiguration('source'),
                "' == 'localmap_v15' else 'false'"]),
        }.items(),
    )

    lio = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='fast_lio',
        output='screen',
        parameters=[
            os.path.join(lio_share, 'config', 'lio_sim.yaml'),
            {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                            value_type=bool)},
        ],
        condition=_is('fastlio_m2'),
    )

    lio_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lio_body_to_base_link',
        output='log',
        arguments=['--x', '-0.010598', '--y', '0.0', '--z', '-0.108336',
                   '--roll', '0.0', '--pitch', '-0.0872665', '--yaw', '0.0',
                   '--frame-id', 'lio_body', '--child-frame-id', 'base_link'],
        parameters=[{'use_sim_time': ParameterValue(
            LaunchConfiguration('use_sim_time'), value_type=bool)}],
        condition=_is('fastlio_m2'),
    )

    enu = Node(
        package='a3d_nav',
        executable='enu_bridge',
        name='enu_bridge',
        output='screen',
        parameters=[{
            'lio_map_frame': 'map',
            'enu_frame': 'enu',
            'base_frame': 'base_link',
            'gnss_topic': '/gnss/fix',
            'lio_local_map_topic': '/lio/local_map',
            'enu_local_map_topic': '/enu/local_map',
            'odom_topic': '/odom_enu',
            'rate_hz': 10.0,
            'map_rate_hz': 5.0,
            'gnss_update_hz': 1.0,
            'gnss_ref_mode': 'fixed',
            'gnss_ref_lat': 39.9042,
            'gnss_ref_lon': 116.4074,
            'gnss_sigma': 1.0,
            'gnss_gate_chi2': 9.21,
            'initial_psi': 0.0,
            'auto_align': False,
            'update_psi': False,
            'auto_align_min_dist': 5.0,
            'reanchor_time': 10.0,
            'reanchor_dist': 2.0,
            'log_csv': LaunchConfiguration('enu_log_csv'),
            'cmd_topic': '/a3d/motion_setpoint',
            'zupt_enable': True,
            'zupt_v_eps': 0.03,
            'zupt_w_eps': 0.10,
            'cmd_timeout': 0.5,
            'max_lio_speed': 0.6,
            'degraded_reanchor_time': 2.0,
            'degraded_reanchor_rejects': 3,
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                           value_type=bool),
        }],
        condition=_is('fastlio_m2'),
    )

    surface = Node(
        package='a3d_nav',
        executable='surface_builder',
        name='surface_builder',
        output='screen',
        parameters=[
            os.path.join(a3d_share, 'config', 'surface_params.yaml'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'resolution': 0.20,
                'min_component_cells': 15,
                'dump_dir': LaunchConfiguration('surface_dump_dir'),
                'dump_every': 50,
                'dump_max': 30,
                'freeze_on_degraded': True,
            },
        ],
        condition=_is('fastlio_m2'),
    )

    a3d = Node(
        package='a3d_nav',
        executable='a3d_e_node',
        name='a3d_e_node',
        output='screen',
        parameters=[
            os.path.join(a3d_share, 'config', 'a3d_params.yaml'),
            os.path.join(a3d_share, 'config', 'a3d_e_params.yaml'),
            {
                'source': LaunchConfiguration('source'),
                'goal_x': ParameterValue(LaunchConfiguration('goal_x'),
                                         value_type=float),
                'goal_y': ParameterValue(LaunchConfiguration('goal_y'),
                                         value_type=float),
                'goal_tolerance': 1.0,
                'v_max': ParameterValue(LaunchConfiguration('v_max'),
                                        value_type=float),
                'drive_mode': 'angle',
                'control_rate_hz': 16.0,
                'warmup_frames': 60,
                'scan_enabled': False,
                'scan_before_escape': False,
                'startup_spin': False,
                'pose_predict': True,
                'predict_max_correction': 0.0,
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool),
                'map_frame': PythonExpression([
                    "'enu' if '", LaunchConfiguration('source'),
                    "' == 'fastlio_m2' or '", LaunchConfiguration('localmap_frame'),
                    "' == 'enu' else 'odom'"]),
                'local_map_topic': '/a3d/local_surface',
                'use_gnss_goal': False,
                'log_csv': LaunchConfiguration('log_csv'),
                'escape_csv': LaunchConfiguration('escape_csv'),
                'debug_dir': LaunchConfiguration('debug_dir'),
                'escape_selector': 'sa',
                'sa_seed': ParameterValue(LaunchConfiguration('sa_seed'),
                                          value_type=int),
                'phase_stop_deg': ParameterValue(
                    LaunchConfiguration('phase_stop_deg'), value_type=float),
                'cloud_topic': '/livox/lidar/points',
                'imu_topic': '/livox/imu',
                'odom_topic': '/odom',
                'use_odom_twist': True,
                'icp_mode': LaunchConfiguration('icp_mode'),
                'yaw_source': LaunchConfiguration('yaw_source'),
                'localmap_frame': LaunchConfiguration('localmap_frame'),
                'source_warmup_frames': 10,
            },
        ],
    )

    lower_emulator = Node(
        package='a3d_nav',
        executable='lower_emulator',
        name='lower_emulator',
        output='screen',
        parameters=[{
            'forward_speed': 0.30,
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                           value_type=bool),
        }],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('lower_transport'), "' == 'sim'"])),
    )

    lower_bridge = Node(
        package='a3d_nav',
        executable='lower_bridge',
        name='lower_bridge',
        output='screen',
        parameters=[{
            'transport': LaunchConfiguration('lower_transport'),
            'port': LaunchConfiguration('lower_port'),
            'baud': ParameterValue(LaunchConfiguration('lower_baud'),
                                   value_type=int),
            'rate_hz': ParameterValue(LaunchConfiguration('lower_rate'),
                                      value_type=float),
            'turn_min_deg': 2.0,
            'turn_max_deg': 6.0,
            'forward_min_mm': 15.0,
            'forward_max_mm': 50.0,
            'wait_for_done': True,
            'control_mode': 'direct',
            'startup_spin_deg': 0.0,
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                           value_type=bool),
        }],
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
        DeclareLaunchArgument('source', default_value='fastlio_m2',
                              choices=['fastlio_m2', 'localmap_v15']),
        DeclareLaunchArgument('world', default_value='a3d_concave.sdf'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('goal_x', default_value='26.0'),
        DeclareLaunchArgument('goal_y', default_value='0.0'),
        DeclareLaunchArgument('v_max', default_value='0.28'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='auto'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('sa_seed', default_value='7'),
        DeclareLaunchArgument('phase_stop_deg', default_value='30.0'),
        # Experimental V1.5 LocalMap option; 'z' is known to diverge on
        # obstacles/slopes (see README §0.5). Default remains 'none'.
        DeclareLaunchArgument('icp_mode', default_value='none',
                              choices=['none', 'z', '4dof']),
        # V1.5 yaw source: 'imu' is the historical behaviour, 'fused' enables
        # the P0 gyro-bias/ZARU correction.  V2 ignores this parameter.
        DeclareLaunchArgument('yaw_source', default_value='imu',
                              choices=['imu', 'fused', 'odom']),
        # V1.5 output frame: 'odom' is the historical baseline; 'enu' is V3
        # (local map still in odom, pose/world re-expressed by GNSS EKF).
        DeclareLaunchArgument('localmap_frame', default_value='odom',
                              choices=['odom', 'enu']),
        DeclareLaunchArgument('log_csv', default_value=os.path.expanduser(
            '~/.ros/a3d_compare.csv')),
        DeclareLaunchArgument('enu_log_csv', default_value=''),
        DeclareLaunchArgument('escape_csv', default_value=''),
        DeclareLaunchArgument('debug_dir', default_value=''),
        DeclareLaunchArgument('surface_dump_dir', default_value=''),
        DeclareLaunchArgument('lower_transport', default_value='sim'),
        DeclareLaunchArgument('lower_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lower_baud', default_value='115200'),
        DeclareLaunchArgument('lower_rate', default_value='30.0'),
        sim,
        lio,
        lio_to_base,
        enu,
        surface,
        a3d,
        lower_emulator,
        lower_bridge,
        rviz,
    ])
