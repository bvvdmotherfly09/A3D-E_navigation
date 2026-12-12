#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Add a kinematic VelocityControl plugin to the local UGV URDF (experiment machine only).

The tracked-vehicle contact model produces no traction in this environment (verified
also with the stock gz-sim demo world).  Adding VelocityControl makes the base move
kinematically while TrackedVehicle keeps publishing /odom, so sensing and odometry
stay consistent.  A .bak_kin backup is kept; revert with revert_kinematic_base.py.
"""
import os
import shutil

SRC = '/home/Villiers/a3d_ws/src/ugv_description/urdf/ugv.urdf.xacro'
BAK = SRC + '.bak_kin'

if not os.path.exists(BAK):
    shutil.copy2(SRC, BAK)
    print('backup ->', BAK)

txt = open(SRC, encoding='utf-8').read()
if 'velocity-control-system' in txt:
    print('already patched')
    raise SystemExit(0)

plugin = '''  <gazebo>
    <plugin filename="ignition-gazebo-velocity-control-system"
            name="ignition::gazebo::systems::VelocityControl">
      <topic>/model/ugv/cmd_vel</topic>
    </plugin>
  </gazebo>

</robot>'''
assert txt.rstrip().endswith('</robot>')
txt = txt.rstrip()[:-len('</robot>')] + plugin + '\n'
open(SRC, 'w', encoding='utf-8').write(txt)
print('patched', SRC)
