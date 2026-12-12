#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""D1 batch v2: maze + maze_pillars, kinematic base, 120 s node window."""
import json
import re

RUN = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_run.sh'
t = open(RUN, encoding='utf-8').read()
if 'sleep 95' in t:
    t = t.replace('sleep 95', 'sleep 120', 1)
    open(RUN, 'w', encoding='utf-8').write(t)
    print('node window -> 120 s')
else:
    print('sleep 95 not found; current:', re.findall(r'sleep \d+', t))

BATCH = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_batch2.py'
b = open(BATCH, encoding='utf-8').read()
b = b.replace("for w in ['maze.sdf', 'rubicon.sdf']", "for w in ['maze.sdf', 'maze_pillars.sdf']")
b = b.replace('timeout=220', 'timeout=260')
open(BATCH, 'w', encoding='utf-8').write(b)
print('batch worlds -> maze + maze_pillars')
