#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Write a Rubicon heightfield world with the terrain shifted in z by a per-run offset.

Usage: python3 make_rubicon_hf_world.py <dz> <out_world.sdf>

Shifting the terrain so the local ground at the start point is ~z=0 keeps the
2.5D map consistent with the planar odometry frame (odom z is always 0).
"""
import os
import sys

SIZE_X, SIZE_Y, SIZE_Z = 37.5, 37.5, 5.0
hf_path = os.path.expanduser('~/.cache/rubicon_hf/heightmap.png')
dz = float(sys.argv[1])
out = sys.argv[2]

world = f'''<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="challenge">
    <physics name="2ms" type="dartsim">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
    </physics>
    <scene>
      <ambient>.4 .4 .4</ambient>
      <sky></sky>
    </scene>

    <model name="terrain">
      <static>true</static>
      <pose>0 0 {dz} 0 0 0</pose>
      <link name="terrain_link">
        <collision name="terrain_collision">
          <geometry>
            <heightmap>
              <uri>file://{hf_path}</uri>
              <size>{SIZE_X} {SIZE_Y} {SIZE_Z}</size>
              <pos>0 0 0</pos>
            </heightmap>
          </geometry>
        </collision>
        <visual name="terrain_visual">
          <geometry>
            <heightmap>
              <uri>file://{hf_path}</uri>
              <size>{SIZE_X} {SIZE_Y} {SIZE_Z}</size>
              <pos>0 0 0</pos>
              <texture>
                <diffuse>0.75 0.72 0.66 1</diffuse>
                <normal>0 0 1</normal>
                <size>2</size>
              </texture>
            </heightmap>
          </geometry>
        </visual>
      </link>
    </model>

    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics" />
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands" />
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster" />
    <plugin filename="ignition-gazebo-contact-system" name="ignition::gazebo::systems::Contact" />
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors" />
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu" />
    <plugin filename="ignition-gazebo-navsat-system" name="ignition::gazebo::systems::NavSat" />
    <light name="sun" type="directional">
      <cast_shadows>1</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.5 -1</direction>
    </light>
  </world>
</sdf>
'''
open(out, 'w', encoding='utf-8').write(world)
print('written', out, 'dz=', dz)
