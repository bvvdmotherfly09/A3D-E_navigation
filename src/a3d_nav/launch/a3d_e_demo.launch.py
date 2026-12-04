#!/usr/bin/env python3
"""Start the UGV simulation + FAST-LIO2 + the A3D-E navigation node.

A3D-E is the same A3D baseline with the escape layer enabled; both share
fast_lio for odometry and the 15 m local map.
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
            'publish_odom_tf': 'false',
        }.items(),
    )

    lio = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='fast_lio',
        output='screen',
        parameters=[
            LaunchConfiguration('lio_config'),
            {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                            value_type=bool)},
        ],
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
                'dbscan_enabled': ParameterValue(LaunchConfiguration('dbscan_enabled'),
                                                 value_type=bool),
                'control_rate_hz': ParameterValue(
                    LaunchConfiguration('control_rate_hz'), value_type=float),
                'pose_predict': ParameterValue(
                    LaunchConfiguration('pose_predict'), value_type=bool),
                'pose_update_hz': ParameterValue(
                    LaunchConfiguration('pose_update_hz'), value_type=float),
                'predict_v_scale': ParameterValue(
                    LaunchConfiguration('predict_v_scale'), value_type=float),
                'predict_w_scale': ParameterValue(
                    LaunchConfiguration('predict_w_scale'), value_type=float),
                'a3d_voxel': ParameterValue(
                    LaunchConfiguration('a3d_voxel'), value_type=float),
                'warmup_frames': ParameterValue(
                    LaunchConfiguration('warmup_frames'), value_type=int),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool),
                # The ENU bridge owns the global frame and GNSS.  A3D plans
                # directly in ENU against the ENU goal given by the operator.
                'map_frame': 'enu',
                'local_map_topic': '/enu/local_map',
                'use_gnss_goal': False,
                'scan_enabled': ParameterValue(
                    LaunchConfiguration('scan_enabled'), value_type=bool),
                'scan_rate': ParameterValue(
                    LaunchConfiguration('scan_rate'), value_type=float),
                'scan_timeout': ParameterValue(
                    LaunchConfiguration('scan_timeout'), value_type=float),
            },
        ],
    )


    # ENU bridge: LIO increments + gated GNSS -> ENU pose/TF and ENU 15 m map.
    # A3D/A3D-E are configured with map_frame:=enu and /enu/local_map.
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
            'gnss_update_hz': ParameterValue(
                LaunchConfiguration('gnss_update_hz'), value_type=float),
            'gnss_ref_mode': LaunchConfiguration('gnss_ref_mode'),
            'gnss_ref_lat': ParameterValue(
                LaunchConfiguration('gnss_ref_lat'), value_type=float),
            'gnss_ref_lon': ParameterValue(
                LaunchConfiguration('gnss_ref_lon'), value_type=float),
            'gnss_sigma': ParameterValue(
                LaunchConfiguration('gnss_sigma'), value_type=float),
            'gnss_gate_chi2': 9.21,
            'initial_psi': ParameterValue(
                LaunchConfiguration('initial_psi'), value_type=float),
            'auto_align': ParameterValue(
                LaunchConfiguration('auto_align'), value_type=bool),
            'update_psi': ParameterValue(
                LaunchConfiguration('update_psi'), value_type=bool),
            'auto_align_min_dist': 5.0,
            'reanchor_time': 10.0,
            'reanchor_dist': 2.0,
            'log_csv': LaunchConfiguration('enu_log_csv'),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                           value_type=bool),
        }],
    )

    lower_emulator = Node(
        package='a3d_nav',
        executable='lower_emulator',
        name='lower_emulator',
        output='screen',
        parameters=[{
            'forward_speed': ParameterValue(LaunchConfiguration('lower_speed'),
                                            value_type=float),
            'speed_scale': ParameterValue(
                LaunchConfiguration('sim_speed_scale'), value_type=float),
            'yaw_scale': ParameterValue(
                LaunchConfiguration('sim_yaw_scale'), value_type=float),
            'cmd_delay': ParameterValue(
                LaunchConfiguration('sim_cmd_delay'), value_type=float),
            'v_deadband': ParameterValue(
                LaunchConfiguration('sim_v_deadband'), value_type=float),
            'w_deadband': ParameterValue(
                LaunchConfiguration('sim_w_deadband'), value_type=float),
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
        DeclareLaunchArgument('log_csv', default_value=os.path.expanduser('~/.ros/a3d_run.csv')),
        DeclareLaunchArgument('dump_npy', default_value=''),
        DeclareLaunchArgument('debug_dir', default_value=''),
        DeclareLaunchArgument('dump_every', default_value='60'),
        DeclareLaunchArgument('dump_max', default_value='4'),
        DeclareLaunchArgument('dbscan_enabled', default_value='true'),
        DeclareLaunchArgument('control_rate_hz', default_value='16.0',
                              description='fr2: A3D control frame rate [Hz]'),
        DeclareLaunchArgument('pose_predict', default_value='true',
                              description='dead-reckon the pose between LIO anchors'),
        DeclareLaunchArgument('pose_update_hz', default_value='0.0',
                              description='fr1 cap for LIO anchors; 0 = every frame'),
        DeclareLaunchArgument('predict_v_scale', default_value='1.0',
                              description='track forward scale for dead reckoning'),
        DeclareLaunchArgument('predict_w_scale', default_value='1.0',
                              description='track yaw-rate scale for dead reckoning'),
        DeclareLaunchArgument('sim_speed_scale', default_value='1.0',
                              description='emulator: forward slip scale'),
        DeclareLaunchArgument('sim_yaw_scale', default_value='1.0',
                              description='emulator: turn-efficiency scale'),
        DeclareLaunchArgument('sim_cmd_delay', default_value='0.0',
                              description='emulator: command latency [s]'),
        DeclareLaunchArgument('sim_v_deadband', default_value='0.0',
                              description='emulator: forward dead-band [m/s]'),
        DeclareLaunchArgument('sim_w_deadband', default_value='0.0',
                              description='emulator: yaw dead-band [rad/s]'),
        DeclareLaunchArgument('a3d_voxel', default_value='0.20'),
        DeclareLaunchArgument('warmup_frames', default_value='60',
                              description='ENU bridge settles before A3D plans'),
        DeclareLaunchArgument('gnss_ref_mode', default_value='fixed',
                              description='fixed = use gnss_ref_lat/lon; first = first fix'),
        DeclareLaunchArgument('gnss_ref_lat', default_value='39.9042',
                              description='ENU origin latitude (sim world reference)'),
        DeclareLaunchArgument('gnss_ref_lon', default_value='116.4074',
                              description='ENU origin longitude (sim world reference)'),
        DeclareLaunchArgument('gnss_sigma', default_value='1.2',
                              description='fallback GNSS horizontal sigma [m]'),
        DeclareLaunchArgument('gnss_update_hz', default_value='1.0',
                              description='low-rate GNSS/EKF update [Hz]'),
        DeclareLaunchArgument('initial_psi', default_value='0.0',
                              description='initial map->ENU yaw [rad]; auto_align refines it'),
        DeclareLaunchArgument('auto_align', default_value='false',
                              description='optional: bootstrap map->ENU yaw after 5 m; off in sim because map==ENU'),
        DeclareLaunchArgument('update_psi', default_value='false',
                              description='experimental: let GNSS update psi after enough turning'),
        DeclareLaunchArgument('scan_enabled', default_value='false',
                              description='in-place 360 deg scan before navigation'),
        DeclareLaunchArgument('scan_rate', default_value='0.6',
                              description='scan turn rate [rad/s]'),
        DeclareLaunchArgument('scan_timeout', default_value='45.0',
                              description='scan timeout [s]'),
        DeclareLaunchArgument('enu_log_csv', default_value='',
                              description='optional ENU EKF diagnostic CSV'),
        DeclareLaunchArgument('lio_config', default_value=os.path.join(
            lio_share, 'config', 'lio_sim.yaml')),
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
                              description='Random rear-side point chain (V1.2); '
                                          'false = sector-only E2 ablation'),
        DeclareLaunchArgument('escape_csv', default_value=''),
        DeclareLaunchArgument('sa_seed', default_value='7'),
        DeclareLaunchArgument('phase_stop_deg', default_value='30.0',
                              description='Escape-chain phase stop threshold [deg].'),
        DeclareLaunchArgument('startup_spin', default_value='false',
                              description='Lower-bridge action spin (L,90 x 4); '
                                          'off by default, the node SCAN is used.'),
        DeclareLaunchArgument('startup_spin_deg', default_value='0.0'),
        DeclareLaunchArgument('startup_spin_chunk_deg', default_value='90.0'),
        DeclareLaunchArgument('startup_spin_timeout', default_value='60.0'),
        sim,
        lio,
        lio_to_base,
        enu,
        a3d,
        lower_emulator,
        lower_bridge,
        rviz,
    ])
