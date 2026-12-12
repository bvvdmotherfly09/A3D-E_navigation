#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Rewrite d1_run.sh pose/world block for the kinematic-base D1 rerun.

Key changes:
  * spawn_yaw = 0 (odom yaw starts at 0, so the body must face +x at spawn)
  * goal passed in the odom frame (world goal - spawn origin)
  * Rubicon uses a per-run heightfield world shifted so the start ground is z=0
"""
import re

PATH = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_run.sh'
txt = open(PATH, encoding='utf-8').read()

start = txt.index('python3 - "$W" "$PAIR" "$SEED"')
end = txt.index('ros2 launch ugv_gazebo')
new_block = '''python3 - "$W" "$PAIR" "$SEED" > "$OUT/pose.txt" <<'EOF'
import json, sys, math
w, pi, seed = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
d = json.load(open('/mnt/d/Dev/Projects/A3D-E/_cache/d1_pairs.json'))
p = d[w + '.sdf']['pairs'][pi-1]
sx, sy = p['start']; gx, gy = p['goal']
gyaw = math.atan2(gy-sy, gx-sx)
offs = [(0,0,0), (0.25,0,0)]
dx, dy, dyaw = offs[seed-1]
wx = sx + math.cos(gyaw)*dx - math.sin(gyaw)*dy
wy = sy + math.sin(gyaw)*dx + math.cos(gyaw)*dy
# goal in odom frame: odom origin is the spawn point
gxo = gx - sx
gyo = gy - sy
z0 = float(p.get('start_z_hf', p.get('start_z', 0.0)))
spawn_z = 0.25 if w == 'rubicon.sdf' else 0.4
print(f'{wx} {wy} 0.0 {gxo} {gyo} {spawn_z} {z0}')
EOF
read -r SX SY SYAW GX GY SPAWNZ GROUNDZ < "$OUT/pose.txt"

if [ "$W" = "rubicon" ]; then
  python3 /mnt/d/Dev/Projects/A3D-E/_cache/make_rubicon_hf_world.py "-$GROUNDZ" "$OUT/world.sdf" >/dev/null
else
  python3 /mnt/d/Dev/Projects/A3D-E/_cache/patch_dune_world.py "$HOME/RoboTerrain/ros2_ws/src/roverrobotics_ros2/roverrobotics_gazebo/worlds/${W}.sdf" "$OUT/world.sdf" >/dev/null
fi

'''
txt = txt[:start] + new_block + txt[end:]
open(PATH, 'w', encoding='utf-8').write(txt)
print('rewrote', PATH)
