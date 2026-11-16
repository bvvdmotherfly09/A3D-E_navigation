#!/usr/bin/env python3
"""Print the travelled path length (m) recorded so far in an A3D run CSV."""
import csv
import math
import sys

try:
    rows = list(csv.DictReader(open(sys.argv[1], newline="")))
except Exception:
    print("0")
    raise SystemExit(0)

p = 0.0
for a, b in zip(rows, rows[1:]):
    try:
        dx = float(b["x"]) - float(a["x"])
        dy = float(b["y"]) - float(a["y"])
    except (KeyError, ValueError):
        continue
    d = math.hypot(dx, dy)
    if d < 2.0:
        p += d
print(f"{p:.3f}")
