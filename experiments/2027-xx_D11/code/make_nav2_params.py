#!/usr/bin/env python3
"""Build Nav2 params for D11 DWB baseline: mapless rolling costmaps, pointcloud."""
import sys
import yaml

src = '/mnt/d/Dev/Projects/A3D-E/_cache/nav2_params_default.yaml'
dst = '/mnt/d/Dev/Projects/A3D-E/_cache/nav2_dwb_params.yaml'
p = yaml.safe_load(open(src, encoding='utf-8'))

pub = p['bt_navigator']['ros__parameters']
pub['global_frame'] = 'odom'

for key in ('local_costmap', 'global_costmap'):
    c = p[key][key]['ros__parameters']
    c['global_frame'] = 'odom'
    c['robot_base_frame'] = 'base_link'
    c['use_sim_time'] = True
    c['rolling_window'] = True
    c['robot_radius'] = 0.28
    c['resolution'] = 0.05 if key == 'local_costmap' else 0.10
    c['width'] = 8 if key == 'local_costmap' else 30
    c['height'] = 8 if key == 'local_costmap' else 30
    c['track_unknown_space'] = False
    c['plugins'] = ['obstacle_layer', 'inflation_layer']
    c['obstacle_layer'] = {
        'plugin': 'nav2_costmap_2d::ObstacleLayer',
        'enabled': True,
        'observation_sources': 'cloud',
        'cloud': {
            'topic': '/livox/lidar/points',
            'max_obstacle_height': 1.5,
            'min_obstacle_height': 0.10,
            'clearing': True,
            'marking': True,
            'data_type': 'PointCloud2',
            'raytrace_max_range': 6.0,
            'raytrace_min_range': 0.0,
            'obstacle_max_range': 6.0,
            'obstacle_min_range': 0.0,
        },
    }
    c['inflation_layer'] = {
        'plugin': 'nav2_costmap_2d::InflationLayer',
        'cost_scaling_factor': 3.0,
        'inflation_radius': 0.55,
    }
    c['always_send_full_costmap'] = True
    for k in ('voxel_layer', 'static_layer'):
        c.pop(k, None)

c = p['controller_server']['ros__parameters']
c['controller_frequency'] = 16.0
c['progress_checker']['required_movement_radius'] = 0.2
c['progress_checker']['movement_time_allowance'] = 20.0
c['general_goal_checker']['xy_goal_tolerance'] = 0.40
c['general_goal_checker']['yaw_goal_tolerance'] = 0.5
f = c['FollowPath']
f['max_vel_x'] = 0.28
f['max_speed_xy'] = 0.28
f['max_vel_theta'] = 0.8
f['vx_samples'] = 12
f['vtheta_samples'] = 20
f['sim_time'] = 1.5
f['xy_goal_tolerance'] = 0.40
f['trans_stopped_velocity'] = 0.10

pl = p['planner_server']['ros__parameters']
pl['expected_planner_frequency'] = 5.0
pl['GridBased']['use_astar'] = False
pl['GridBased']['allow_unknown'] = True
pl['GridBased']['tolerance'] = 0.5

vs = p['velocity_smoother']['ros__parameters']
vs['max_velocity'] = [0.28, 0.0, 0.8]
vs['min_velocity'] = [-0.28, 0.0, -0.8]
vs['max_accel'] = [1.0, 0.0, 2.0]
vs['max_decel'] = [-1.0, 0.0, -2.0]

yaml.safe_dump(p, open(dst, 'w', encoding='utf-8'), sort_keys=False)
print('written', dst)
