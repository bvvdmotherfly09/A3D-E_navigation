#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""D1 harness v2: denser lidar (96 vertical lines), gravity LPF, mesh Rubicon.

Changes
  * URDF (src + install): vertical lidar samples 32 -> 96 (denser ground returns;
    the uniform grid approximates the real non-repetitive Mid-360 scan).
  * d1_run.sh: add -p gravity_lpf_tau:=0.5; Rubicon uses the mesh world with spawn
    at terrain_z + 0.35 instead of the shifted heightfield.
"""
SRC = '/home/Villiers/a3d_ws/src/ugv_description/urdf/ugv.urdf.xacro'
INST = '/home/Villiers/a3d_ws/install/ugv_description/share/ugv_description/urdf/ugv.urdf.xacro'

for p in (SRC, INST):
    t = open(p, encoding='utf-8').read()
    t = t.replace('<samples>32</samples>', '<samples>96</samples>')
    open(p, 'w', encoding='utf-8').write(t)
    print('lidar samples -> 96:', p)

RUN = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_run.sh'
t = open(RUN, encoding='utf-8').read()

# gravity LPF
old_goal = '-p goal_tolerance:=0.5 -p startup_spin:=true -p startup_spin_timeout:=25.0 -p escape_enabled:=false'
assert old_goal in t
t = t.replace(old_goal, old_goal + ' -p gravity_lpf_tau:=0.5')

# Rubicon: mesh world, spawn above local terrain
old_world = '''if [ "$W" = "rubicon" ]; then
  python3 /mnt/d/Dev/Projects/A3D-E/_cache/make_rubicon_hf_world.py "-$GROUNDZ" "$OUT/world.sdf" >/dev/null
else'''
assert old_world in t
new_world = '''if [ "$W" = "rubicon" ]; then
  python3 /mnt/d/Dev/Projects/A3D-E/_cache/patch_rubicon_world.py "$HOME/RoboTerrain/ros2_ws/src/roverrobotics_ros2/roverrobotics_gazebo/worlds/${W}.sdf" "$OUT/world.sdf" 0 >/dev/null
else'''
t = t.replace(old_world, new_world)

old_spawn = "spawn_z = 0.25 if w == 'rubicon.sdf' else 0.4"
assert old_spawn in t
t = t.replace(old_spawn, "spawn_z = (z0 + 0.35) if w == 'rubicon.sdf' else 0.4")

open(RUN, 'w', encoding='utf-8').write(t)
print('d1_run.sh updated')
