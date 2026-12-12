import os
import sys

src = sys.argv[1]
dst = sys.argv[2]
txt = open(src, encoding='utf-8').read()
plugins = """
    <plugin name='ignition::gazebo::systems::Sensors' filename='ignition-gazebo-sensors-system'/>
    <plugin name='ignition::gazebo::systems::Imu' filename='ignition-gazebo-imu-system'/>
    <plugin name='ignition::gazebo::systems::NavSat' filename='ignition-gazebo-navsat-system'/>
"""
if 'ignition-gazebo-sensors-system' not in txt:
    txt = txt.replace('</world>', plugins + '\n    </world>')
open(dst, 'w', encoding='utf-8').write(txt)
print('written', dst)
