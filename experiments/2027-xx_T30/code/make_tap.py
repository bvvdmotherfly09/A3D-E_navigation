#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Build a tapping copy of d1_run.sh: record /cmd_vel and /odom right after node start."""
src = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_run.sh'
dst = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_tap.sh'
txt = open(src).read()
tap = ('sleep 24\n'
       'timeout 3 ros2 topic echo /cmd_vel > "$OUT/cmd_tap.txt" 2>&1 || true\n'
       'timeout 3 ros2 topic echo /odom > "$OUT/odom_tap.txt" 2>&1 || true\n'
       'sleep 41\n')
assert 'sleep 75' in txt
txt = txt.replace('sleep 75', tap, 1)
open(dst, 'w').write(txt)
print('written', dst)
