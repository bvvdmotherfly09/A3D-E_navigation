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
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# --------------------------------------------------------------------------- #
# Spawn height
# --------------------------------------------------------------------------- #
# base_link sits this far above the track contact patch (see ugv.urdf.xacro).
BASE_Z = 0.09
# How far above the ideal contact height the model is released.  A 2.7 cm drop
# is not enough for the tracked vehicle to settle (valley at spawn_z=0.65 never
# moved), while 20 cm works on every heightmap world tested.
CLEARANCE = 0.20


def _clamp01(v: float) -> float:
    return 0.0 if v < 0.0 else (1.0 if v > 1.0 else v)


def _ground_height(world_path: str, x: float, y: float):
    """Return (height, source) of the terrain under (x, y) in world coordinates.

    Supports the two kinds of world used here: a `<heightmap>` (gazebo samples
    the PNG with row 0 at +y, column 0 at -x) and a big static ground box.
    """
    try:
        with open(world_path, encoding='utf-8', errors='ignore') as fh:
            text = fh.read()
    except OSError as exc:
        return None, f'unreadable world ({exc})'

    m = re.search(r'<heightmap>(.*?)</heightmap>', text, re.S)
    if m:
        block = m.group(1)
        uri = re.search(r'<uri>([^<]+)</uri>', block)
        size = re.search(r'<size>([^<]+)</size>', block)
        pos = re.search(r'<pos>([^<]+)</pos>', block)
        if not (uri and size):
            return None, 'heightmap without uri/size'
        try:
            dims = [float(v) for v in size.group(1).split()]
        except ValueError:
            return None, 'unparsable heightmap size'
        if len(dims) < 3:
            return None, 'heightmap size has fewer than 3 components'
        px, py, pz = dims[0], dims[1], dims[2]
        ox = oy = oz = 0.0
        if pos:
            try:
                pvals = [float(v) for v in pos.group(1).split()]
                ox, oy = pvals[0], pvals[1]
                oz = pvals[2] if len(pvals) > 2 else 0.0
            except ValueError:
                pass
        img = uri.group(1)
        if not os.path.isabs(img):
            img = os.path.join(os.path.dirname(world_path), img)
        try:
            from PIL import Image
            gray = Image.open(img).convert('L')
        except Exception as exc:                     # noqa: BLE001
            return None, f'cannot read {img} ({exc})'
        ncol, nrow = gray.size
        col = _clamp01((x - ox) / px + 0.5) * (ncol - 1)
        row = _clamp01(0.5 - (y - oy) / py) * (nrow - 1)
        value = gray.getpixel((int(round(col)), int(round(row))))
        return oz + float(value) / 255.0 * pz, f'heightmap {os.path.basename(img)}'

    for box in re.finditer(r'<box>\s*<size>([^<]+)</size>\s*</box>', text):
        try:
            dims = [float(v) for v in box.group(1).split()]
        except ValueError:
            continue
        if len(dims) >= 3 and dims[0] >= 20.0 and dims[1] >= 20.0:
            return dims[2] / 2.0, 'large ground box (top face)'
    return None, 'no heightmap or ground plane found'


def _resolve_spawn_z(world_path: str, x: float, y: float, requested: str):
    """`spawn_z:=auto` -> terrain height under (x, y) + base offset + clearance."""
    req = str(requested).strip().lower()
    if req not in ('', 'auto'):
        try:
            return f'{float(req):.3f}', 'explicit argument'
        except ValueError:
            return 'auto', f'unparsable spawn_z {requested!r}'
    ground, source = _ground_height(world_path, x, y)
    if ground is None:
        fallback = 0.65
        print(f'[sim.launch] spawn_z=auto but {source}; falling back to {fallback}')
        return f'{fallback:.3f}', source
    z = ground + BASE_Z + CLEARANCE
    print(f'[sim.launch] spawn_z=auto: ground({x:.1f}, {y:.1f})={ground:.3f} m '
          f'from {source} -> z={z:.3f} m (drop {CLEARANCE:.2f} m)')
    return f'{z:.3f}', source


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
    spawn_z_raw = LaunchConfiguration('spawn_z').perform(context)
    spawn_yaw = LaunchConfiguration('spawn_yaw').perform(context)
    spawn_z, _spawn_source = _resolve_spawn_z(
        world, float(spawn_x), float(spawn_y), spawn_z_raw)
    if spawn_z == 'auto':                      # unparsable argument: recompute
        spawn_z = '0.65'
    print(f'[sim.launch] world={os.path.basename(world)} spawn=('
          f'{spawn_x}, {spawn_y}, {spawn_z}) [{_spawn_source}]')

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

    # The odom->base_link TF is only for the standalone simulation.  When
    # FAST-LIO runs it owns map -> lio_body -> base_link, so this node must be
    # disabled or base_link would have two parents.
    odom_tf = Node(
        package='ugv_gazebo',
        executable='odom_tf.py',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_topic': LaunchConfiguration('odom_tf_topic'),
        }],
        condition=IfCondition(LaunchConfiguration('publish_odom_tf')),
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
        DeclareLaunchArgument(
            'spawn_z', default_value='auto',
            description='Spawn height [m]. "auto" (default) reads the world\'s '
                        'heightmap at (spawn_x, spawn_y) and releases the model '
                        '0.20 m above the ideal contact height; a number '
                        'overrides it.'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.105',
                              description='Lidar height above base_link [m].'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0872665',
                              description='Lidar pitch [rad]; negative = tilted down.'),
        DeclareLaunchArgument('odom_tf_topic', default_value='/odom',
                              description='Odometry topic used for the odom->base_link TF.'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true',
                              description='Publish odom->base_link TF (disable when '
                                          'FAST-LIO owns the TF tree).'),
        OpaqueFunction(function=_setup),
    ])
