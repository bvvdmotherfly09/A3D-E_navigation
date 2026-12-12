#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Summarise DBG pub v/w and DBG drive values from a node log."""
import re
import sys
from collections import Counter

path = sys.argv[1]
lines = open(path, errors='ignore').read().splitlines()

pub = Counter()
for l in lines:
    m = re.search(r'DBG pub v=(-?[0-9.]+) w=(-?[0-9.]+)', l)
    if m:
        pub[(m.group(1), m.group(2))] += 1
print('distinct (v,w) pairs:', len(pub))
for (v, w), n in pub.most_common(8):
    print('  v=%s w=%s  x%d' % (v, w, n))

drive = [l for l in lines if 'DBG drive' in l]
print('\nDBG drive lines:', len(drive))
for l in drive[:4] + drive[-4:]:
    print(' ', l.split(']: ', 1)[-1][:180])
