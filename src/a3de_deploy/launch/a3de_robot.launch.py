#!/usr/bin/env python3
"""Bring up A3D-E on the real vehicle (no Gazebo, no simulator).

Nodes started:
  * fast_lio      tight-coupled LiDAR-inertial odometry + 15 m local map
  * enu_bridge    LIO increments + gated GNSS -> ENU pose/TF + ENU local map
  * a3d_e_node    the planner + escape layer (from a3d_nav), map_frame=enu
  * lower_bridge  setpoint -> UART1 action protocol (transport=serial)

The Livox driver is NOT started here on purpose: install
``livox_ros_driver2`` and run it with ``xfer_format:=1`` (PointCloud2) before
this launch.  FAST-LIO subscribes to ``/livox/lidar`` + ``/livox/imu``.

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
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    deploy_share = get_package_share_directory('a3de_deploy')
    a3d_share = get_package_share_directory('a3d_nav')
    lio_share = get_package_share_directory('fast_lio')
    robot_yaml = os.path.join(deploy_share, 'config', 'robot.yaml')

    def a(name, default, description=''):
        return DeclareLaunchArgument(name, default_value=default,
                                     description=description)

    args = [
        a('goal_x', '8.0', 'goal x in ENU [m]'),
        a('goal_y', '0.0', 'goal y in ENU [m]'),
        a('port', '/dev/a3de_lower', 'UART1 device (udev symlink)'),
        a('baud', '115200'),
        a('v_max', '0.26', 'cruise speed, must stay below ~0.29 m/s'),
        a('log_csv', os.path.expanduser('~/.ros/a3de/run.csv')),
        a('dry_run', 'false', 'start without the UART bridge'),
        a('startup_spin', 'false',
          'lower-bridge action spin (L,90x4); the node-level scan replaces it'),
        a('scan', 'true', '360 deg scan before navigation and escapes'),
        a('control_mode', 'direct',
          'direct = V,<l>,<r> track rps (needs the newer firmware); '
          'actions = F/B/L/R small steps (works on the stock firmware)'),
        a('lio_config', os.path.join(lio_share, 'config', 'lio_robot.yaml')),
        a('pose_predict', 'true', 'dead-reckon the pose between LIO anchors'),
        a('pose_update_hz', '0.0', 'fr1 cap; 0 = every LIO frame'),
        a('predict_v_scale', '1.0', 'track forward scale (calibrated)'),
        a('predict_w_scale', '1.0', 'track yaw-rate scale (calibrated)'),
        a('predict_max_correction', '0.10',
          'max pose correction per LIO anchor [m]'),
        a('gnss_ref_mode', 'first',
          'first = first fix as ENU origin; fixed = gnss_ref_lat/lon'),
        a('gnss_ref_lat', '0.0', 'ENU origin latitude (fixed mode)'),
        a('gnss_ref_lon', '0.0', 'ENU origin longitude (fixed mode)'),
        a('gnss_sigma', '1.5', 'fallback GNSS horizontal sigma [m]'),
        a('gnss_update_hz', '1.0', 'low-rate GNSS/EKF update [Hz]'),
        a('initial_psi', '0.0',
          'initial map->ENU yaw [rad]; set from a known heading '
          '(e.g. robot facing ENU +x) or estimate with auto_align'),
        a('auto_align', 'false',
          'optional: bootstrap map->ENU yaw after 5 m; set initial_psi '
          'or enable after a straight calibration run'),
        a('update_psi', 'false',
          'experimental: let GNSS update map->ENU yaw after enough turning'),
        a('enu_log_csv', '~/.ros/a3de/enu.csv', 'ENU EKF diagnostic CSV'),
    ]

    lio = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='fast_lio',
        output='screen',
        parameters=[
            LaunchConfiguration('lio_config'),
            {'use_sim_time': False},
        ],
    )

    # lio_body is the Mid-360 IMU frame.  The URDF/vehicle mount puts the IMU
    # at (0.02, 0, 0.107) in base_link with a +5 deg pitch (same as the lidar).
    # On the real vehicle adjust these if the sensor is re-mounted.
    lio_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lio_body_to_base_link',
        output='log',
        arguments=['--x', '-0.010598', '--y', '0.0', '--z', '-0.108336',
                   '--roll', '0.0', '--pitch', '-0.0872665', '--yaw', '0.0',
                   '--frame-id', 'lio_body', '--child-frame-id', 'base_link'],
        parameters=[{'use_sim_time': False}],
    )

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
                'log_csv': LaunchConfiguration('log_csv'),
                'use_sim_time': False,
                'startup_spin': ParameterValue(LaunchConfiguration('startup_spin'),
                                               value_type=bool),
                'scan_enabled': ParameterValue(LaunchConfiguration('scan'), value_type=bool),
                'pose_predict': ParameterValue(
                    LaunchConfiguration('pose_predict'), value_type=bool),
                'pose_update_hz': ParameterValue(
                    LaunchConfiguration('pose_update_hz'), value_type=float),
                'predict_v_scale': ParameterValue(
                    LaunchConfiguration('predict_v_scale'), value_type=float),
                'predict_w_scale': ParameterValue(
                    LaunchConfiguration('predict_w_scale'), value_type=float),
                'predict_max_correction': ParameterValue(
                    LaunchConfiguration('predict_max_correction'), value_type=float),
                'map_frame': 'enu',
                'local_map_topic': '/enu/local_map',
                'use_gnss_goal': False,
            },
        ],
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
            'gnss_update_hz': ParameterValue(
                LaunchConfiguration('gnss_update_hz'), value_type=float),
            'gnss_ref_mode': LaunchConfiguration('gnss_ref_mode'),
            'gnss_ref_lat': ParameterValue(
                LaunchConfiguration('gnss_ref_lat'), value_type=float),
            'gnss_ref_lon': ParameterValue(
                LaunchConfiguration('gnss_ref_lon'), value_type=float),
            'gnss_sigma': ParameterValue(
                LaunchConfiguration('gnss_sigma'), value_type=float),
            'initial_psi': ParameterValue(
                LaunchConfiguration('initial_psi'), value_type=float),
            'auto_align': ParameterValue(
                LaunchConfiguration('auto_align'), value_type=bool),
            'update_psi': ParameterValue(
                LaunchConfiguration('update_psi'), value_type=bool),
            'log_csv': LaunchConfiguration('enu_log_csv'),
            'use_sim_time': False,
        }],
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

    return LaunchDescription(args + [lio, lio_to_base, enu, a3d, bridge])
