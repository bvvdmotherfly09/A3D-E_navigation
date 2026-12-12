import sys
import re

src, dst = sys.argv[1], sys.argv[2]
dz = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
txt = open(src, encoding='utf-8').read()

physics = """
    <physics name='1ms' type='ignored'>
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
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

# Normalise the terrain so the local ground at the start point sits at z=0,
# matching the planar odom frame (diff-drive odom reports z=0).  Without this
# the A3D local map is offset by 1.9-4.0 m in z relative to the robot.
if dz != 0.0 and '<name>Rubicon</name>' in txt:
    txt = re.sub(r'(<name>Rubicon</name>\s*<uri>[^<]*</uri>)',
                 r'\1\n      <pose>0 0 %s 0 0 0</pose>' % ((-dz) if False else dz),
                 txt, count=1)

open(dst, 'w', encoding='utf-8').write(txt)
print('written', dst, 'dz=', dz)
