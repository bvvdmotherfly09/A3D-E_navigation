#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Compute Rubicon terrain elevation at each D1 pair start and write start_z into d1_pairs.json.

Rubicon heightmap: 37.5 x 37.5 m, z scale 5.0 m, rows run +y -> -y (see rubicon_terrain.py).
Robots must spawn slightly above the local terrain, otherwise they land inside/under it.
"""
import json
import os

import numpy as np
from PIL import Image

BASE = '/mnt/d/Dev/Projects/A3D-E/_cache'
MODEL = os.path.expanduser('~/.ignition/fuel/fuel.gazebosim.org/openrobotics/models/Rubicon/2')
SIZE_X, SIZE_Y, SIZE_Z = 37.5, 37.5, 5.0

img = Image.open(os.path.join(MODEL, 'materials/textures/Heightmap.png'))
a = np.array(img).astype(np.float64)
if a.ndim == 3:
    a = a[:, :, 0]
z = a / (65535.0 if a.max() > 255 else 255.0) * SIZE_Z
H, W = z.shape


def terrain_z(x, y):
    ix = int(round((x + SIZE_X / 2) / SIZE_X * (W - 1)))
    iy = int(round((SIZE_Y / 2 - y) / SIZE_Y * (H - 1)))
    ix = max(0, min(W - 1, ix))
    iy = max(0, min(H - 1, iy))
    return float(z[iy, ix])


pairs = json.load(open(os.path.join(BASE, 'd1_pairs.json')))
for w, entry in pairs.items():
    for p in entry['pairs']:
        sx, sy = p['start']
        gx, gy = p['goal']
        p['start_z'] = round(terrain_z(sx, sy), 2)
        p['goal_z'] = round(terrain_z(gx, gy), 2)
        print(w, p['start'], 'terrain_z=%.2f' % p['start_z'], 'goal_z=%.2f' % p['goal_z'])

json.dump(pairs, open(os.path.join(BASE, 'd1_pairs.json'), 'w'), indent=2)
print('saved d1_pairs.json with start_z/goal_z')
