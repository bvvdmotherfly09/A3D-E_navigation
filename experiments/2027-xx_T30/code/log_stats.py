#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Count debug categories in a node log and show state transitions."""
import re
import sys
from collections import Counter

path = sys.argv[1]
lines = open(path, errors='ignore').read().splitlines()
cnt = Counter()
for l in lines:
    for key in ('DBG drive', 'DBG frame', 'DBG pub'):
        if key in l:
            cnt[key] += 1
print('counts:', dict(cnt))
states = Counter()
for l in lines:
    m = re.search(r'state=(\w+)', l)
    if m:
        states[m.group(1)] += 1
print('states:', dict(states))
# show first 3 lines of each state
seen = set()
for i, l in enumerate(lines):
    m = re.search(r'state=(\w+)', l)
    if m and m.group(1) not in seen:
        seen.add(m.group(1))
        print('first', m.group(1), '->', l[:160])
