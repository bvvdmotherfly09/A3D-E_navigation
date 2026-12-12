#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""D1 harness v3: spawn on terrain for Rubicon, lidar 64 lines (keep real-time)."""
SRC = '/home/Villiers/a3d_ws/src/ugv_description/urdf/ugv.urdf.xacro'
INST = '/home/Villiers/a3d_ws/install/ugv_description/share/ugv_description/urdf/ugv.urdf.xacro'
for p in (SRC, INST):
    t = open(p, encoding='utf-8').read()
    t = t.replace('<samples>96</samples>', '<samples>64</samples>')
    open(p, 'w', encoding='utf-8').write(t)
    print('lidar samples -> 64:', p)

RUN = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_run.sh'
t = open(RUN, encoding='utf-8').read()
old = "spawn_z = (z0 + 0.35) if w == 'rubicon.sdf' else 0.4"
assert old in t
t = t.replace(old, "spawn_z = (z0 + 0.35) if (w + '.sdf') == 'rubicon.sdf' else 0.4")
open(RUN, 'w', encoding='utf-8').write(t)
print('d1_run.sh spawn fixed')
