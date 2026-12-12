#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Spawn the kinematic base at its real ride height (0.1 m) instead of 0.4 m.

VelocityControl freezes vertical velocity, so the robot floats at the spawn height.
At 0.4 m the base sits 0.3 m above the floor and the lidar geometry no longer matches
the A3D ground assumptions.  Spawn at 0.1 m so the base stays at its nominal height.
"""
p = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_run.sh'
t = open(p, encoding='utf-8').read()
old = "spawn_z = (z0 + 0.35) if (w + '.sdf') == 'rubicon.sdf' else 0.4"
assert old in t
t = t.replace(old, "spawn_z = (z0 + 0.35) if (w + '.sdf') == 'rubicon.sdf' else 0.10")
open(p, 'w', encoding='utf-8').write(t)
print('maze spawn_z -> 0.10')
