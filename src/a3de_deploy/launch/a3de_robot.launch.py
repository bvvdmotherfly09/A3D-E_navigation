#!/usr/bin/env python3
"""Bring up A3D-E V3 on the real vehicle (no Gazebo, no FAST-LIO).

V3 stack:

  * a3de_odom    /a3d/motion_setpoint + /livox/imu -> /odom + TF odom->base_link
  * a3d_e_node   V1.5 2.5D LocalMap + P0 yaw + low-rate GNSS ENU
                 (source=localmap_v15, localmap_frame=enu)
  * lower_bridge setpoint -> UART1 action protocol (transport=serial)

The Livox driver is NOT started here.  Run it first with ``xfer_format:=1``
(PointCloud2) so it provides ``/livox/lidar`` and ``/livox/imu``.  There is no
FAST-LIO, no M1/M2 and no enu_bridge in this launch.

Examples:
    ros2 launch a3de_deploy a3de_robot.launch.py goal_x:=8 goal_y:=0
    ros2 launch a3de_deploy a3de_robot.launch.py port:=/dev/a3de_lower \
        v_max:=0.24 log_csv:=$HOME/.ros/a3de/run.csv
    ros2 launch a3de_deploy a3de_robot.launch.py dry_run:=true   # no UART

Coordinate notes:
  * goal_x / goal_y are GNSS ENU metres (same origin as /gnss/fix).
  * A3D plans in ENU; the V1.5 LocalMap stays in odom internally.
  * set initial_psi if the robot does not start facing ENU +x.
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
          'lower-bridge action spin; the node-level scan replaces it'),
        a('scan', 'true', '360 deg scan before navigation and escapes'),
        a('control_mode', 'direct',
          'direct = V,<l>,<r> track rps (new firmware); '
          'actions = F/B/L/R small steps (stock firmware)'),
        # ---- topics (real driver defaults) --------------------------------
        a('cloud_topic', '/livox/lidar',
          'PointCloud2 from livox_ros_driver2 (xfer_format:=1)'),
        a('imu_topic', '/livox/imu'),
        a('odom_topic', '/odom'),
        a('gnss_topic', '/gnss/fix'),
        # ---- odom / yaw calibration --------------------------------------
        a('odom_v_scale', '1.0', 'command -> actual forward speed'),
        a('odom_w_scale', '1.0', 'command -> actual yaw rate fallback'),
        a('odom_gyro_scale', '1.0', 'gyro z scale used by a3de_odom'),
        a('odom_use_orientation', 'false',
          'true only if the Livox driver provides a valid AHRS quaternion'),
        a('predict_v_scale', '1.0', 'A3D inter-anchor forward scale'),
        a('predict_w_scale', '1.0', 'A3D inter-anchor yaw-rate scale'),
        a('predict_max_correction', '0.10',
          'max pose correction per V1.5 anchor [m]'),
        # ---- GNSS ENU -----------------------------------------------------
        a('gnss_ref_mode', 'first',
          'first = median of the first 10 fixes; fixed = gnss_ref_lat/lon'),
        a('gnss_ref_lat', '0.0', 'ENU origin latitude (fixed mode)'),
        a('gnss_ref_lon', '0.0', 'ENU origin longitude (fixed mode)'),
        a('gnss_sigma', '1.0', 'fallback GNSS horizontal sigma [m]'),
        a('gnss_min_sigma', '0.6', 'floor after median [m]'),
        a('gnss_update_hz', '1.0', 'low-rate GNSS/EKF update [Hz]'),
        a('gnss_gate_chi2', '13.8', '2D innovation gate (about 3.7 sigma)'),
        a('initial_psi', '0.0',
          'odom -> ENU frame rotation [rad]; set from a known heading'),
        a('gnss_update_psi', 'false',
          'experimental: let GNSS update the frame yaw'),
    ]

    odom = Node(
        package='a3de_deploy',
        executable='a3de_odom',
        name='a3de_odom',
        output='screen',
        parameters=[{
            'twist_topic': '/a3d/motion_setpoint',
            'imu_topic': LaunchConfiguration('imu_topic'),
            'odom_topic': LaunchConfiguration('odom_topic'),
            'frame_id': 'odom',
            'child_frame_id': 'base_link',
            'rate': 30.0,
            'v_scale': ParameterValue(LaunchConfiguration('odom_v_scale'),
                                      value_type=float),
            'w_scale': ParameterValue(LaunchConfiguration('odom_w_scale'),
                                      value_type=float),
            'gyro_scale': ParameterValue(LaunchConfiguration('odom_gyro_scale'),
                                         value_type=float),
            'use_imu_orientation': ParameterValue(
                LaunchConfiguration('odom_use_orientation'), value_type=bool),
            'publish_tf': True,
            'use_sim_time': False,
        }],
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
                'source': 'localmap_v15',
                'localmap_frame': 'enu',
                'map_frame': 'enu',
                'yaw_source': 'fused',
                'cloud_topic': LaunchConfiguration('cloud_topic'),
                'imu_topic': LaunchConfiguration('imu_topic'),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'gnss_topic': LaunchConfiguration('gnss_topic'),
                'use_odom_twist': True,
                'goal_x': ParameterValue(LaunchConfiguration('goal_x'),
                                         value_type=float),
                'goal_y': ParameterValue(LaunchConfiguration('goal_y'),
                                         value_type=float),
                'v_max': ParameterValue(LaunchConfiguration('v_max'),
                                        value_type=float),
                'log_csv': LaunchConfiguration('log_csv'),
                'use_sim_time': False,
                'startup_spin': ParameterValue(
                    LaunchConfiguration('startup_spin'), value_type=bool),
                'scan_enabled': ParameterValue(
                    LaunchConfiguration('scan'), value_type=bool),
                'pose_predict': True,
                'pose_update_hz': 0.0,
                'predict_v_scale': ParameterValue(
                    LaunchConfiguration('predict_v_scale'), value_type=float),
                'predict_w_scale': ParameterValue(
                    LaunchConfiguration('predict_w_scale'), value_type=float),
                'predict_max_correction': ParameterValue(
                    LaunchConfiguration('predict_max_correction'),
                    value_type=float),
                'use_gnss_goal': False,
                'gnss_ref_mode': LaunchConfiguration('gnss_ref_mode'),
                'gnss_ref_lat': ParameterValue(
                    LaunchConfiguration('gnss_ref_lat'), value_type=float),
                'gnss_ref_lon': ParameterValue(
                    LaunchConfiguration('gnss_ref_lon'), value_type=float),
                'gnss_sigma': ParameterValue(
                    LaunchConfiguration('gnss_sigma'), value_type=float),
                'gnss_min_sigma': ParameterValue(
                    LaunchConfiguration('gnss_min_sigma'), value_type=float),
                'gnss_update_hz': ParameterValue(
                    LaunchConfiguration('gnss_update_hz'), value_type=float),
                'gnss_gate_chi2': ParameterValue(
                    LaunchConfiguration('gnss_gate_chi2'), value_type=float),
                'initial_psi': ParameterValue(
                    LaunchConfiguration('initial_psi'), value_type=float),
                'gnss_update_psi': ParameterValue(
                    LaunchConfiguration('gnss_update_psi'), value_type=bool),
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

    return LaunchDescription(args + [odom, a3d, bridge])
