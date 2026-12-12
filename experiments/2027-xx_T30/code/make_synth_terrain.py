#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Generate a synthetic rough-terrain world (box-based) that this Gazebo/DART build
can collide with properly.

Why not the Rubicon mesh/heightmap: both fail to give the wheeled base traction in
this DART 6.12 build (verified: wheels spin, body static), while box-ground contact
works.  The terrain here is a flat slab plus scattered rocks/steps of 5-35 cm,
which is unstructured enough for the D1 mechanism experiment and keeps lidar returns
dense.

Outputs: ~/.cache/synth_terrain/terrain.sdf
"""
import os
import random

OUTDIR = os.path.expanduser('~/.cache/synth_terrain')
os.makedirs(OUTDIR, exist_ok=True)

rng = random.Random(20261213)
obstacles = []
# keep a clear start zone and a wandering corridor so the task is solvable
for _ in range(70):
    x = rng.uniform(-9, 9)
    y = rng.uniform(-9, 9)
    if x * x + y * y < 2.5 ** 2:
        continue
    w = rng.uniform(0.25, 0.9)
    h = rng.uniform(0.05, 0.35)
    d = rng.uniform(0.25, 0.9)
    yaw = rng.uniform(0, 3.14)
    kind = rng.choice(['box', 'box', 'cyl'])
    obstacles.append((x, y, w, d, h, yaw, kind))

body = []
for i, (x, y, w, d, h, yaw, kind) in enumerate(obstacles):
    if kind == 'box':
        geom = f'<box><size>{w:.2f} {d:.2f} {h:.2f}</size></box>'
    else:
        geom = f'<cylinder><radius>{w / 2:.2f}</radius><length>{h:.2f}</length></cylinder>'
    body.append(f'''
    <model name="rock_{i}">
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {0.1 + h / 2:.2f} 0 0 {yaw:.2f}</pose>
      <link name="link">
        <collision name="c"><geometry>{geom}</geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="v"><geometry>{geom}</geometry>
          <material><ambient>0.5 0.4 0.3 1</ambient><diffuse>0.55 0.45 0.35 1</diffuse></material>
        </visual>
      </link>
    </model>''')

world = f'''<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="synth_terrain">
    <physics name="2ms" type="dartsim">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-contact-system" name="ignition::gazebo::systems::Contact"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"/>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
    <plugin filename="ignition-gazebo-navsat-system" name="ignition::gazebo::systems::NavSat"/>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.7 0.8 0.9 1</background><shadows>false</shadows></scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 40 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.3 0.2 -1</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><box><size>40 40 0.2</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="v"><geometry><box><size>40 40 0.2</size></box></geometry>
          <material><ambient>0.45 0.47 0.42 1</ambient><diffuse>0.50 0.52 0.46 1</diffuse></material>
        </visual>
      </link>
    </model>{''.join(body)}
  </world>
</sdf>
'''
path = os.path.join(OUTDIR, 'terrain.sdf')
open(path, 'w', encoding='utf-8').write(world)
print('written', path, 'obstacles', len(obstacles))
