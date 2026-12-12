#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Add <static>true</static> to the Rubicon include in the patched world."""
import re
import sys

src, dst = sys.argv[1], sys.argv[2]
dz = sys.argv[3] if len(sys.argv) > 3 else '0'
txt = open(src, encoding='utf-8').read()

physics = """
    <physics name='2ms' type='dartsim'>
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
    </physics>
"""
plugins = """
    <plugin name='ignition::gazebo::systems::Physics' filename='ignition-gazebo-physics-system' />
    <plugin name='ignition::gazebo::systems::UserCommands' filename='ignition-gazebo-user-commands-system' />
    <plugin name='ignition::gazebo::systems::SceneBroadcaster' filename='ignition-gazebo-scene-broadcaster-system' />
    <plugin name='ignition::gazebo::systems::Contact' filename='ignition-gazebo-contact-system' />
    <plugin name='ignition::gazebo::systems::Sensors' filename='ignition-gazebo-sensors-system' />
    <plugin name='ignition::gazebo::systems::Imu' filename='ignition-gazebo-imu-system' />
    <plugin name='ignition::gazebo::systems::NavSat' filename='ignition-gazebo-navsat-system' />
    <light name='sun' type='directional'>
      <cast_shadows>1</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.5 -1</direction>
    </light>
"""
if '<physics' not in txt:
    txt = re.sub(r'(<world\b[^>]*>)', r'\1' + physics, txt, count=1)
if 'ignition-gazebo-physics-system' not in txt:
    txt = txt.replace('</world>', plugins + '\n  </world>')

# make the terrain model static so wheel/terrain contacts are stable
def add_static(m):
    s = m.group(0)
    if '<static>' in s:
        return s
    return s.replace('<uri>', '<static>true</static>\n      <uri>', 1)

txt = re.sub(r'<include>\s*<name>Rubicon</name>.*?</include>', add_static, txt, flags=re.S)

open(dst, 'w', encoding='utf-8').write(txt)
print('written', dst)
