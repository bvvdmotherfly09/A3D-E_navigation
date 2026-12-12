#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Grep helper that avoids shell quoting problems on Windows->WSL."""
import re
import sys

path = sys.argv[1]
pat = re.compile(sys.argv[2])
limit = int(sys.argv[3]) if len(sys.argv) > 3 else 40
n = 0
for i, line in enumerate(open(path, errors='ignore'), 1):
    if pat.search(line):
        print('%5d %s' % (i, line.rstrip()[:200]))
        n += 1
        if n >= limit:
            break
print('---- matched:', n)
