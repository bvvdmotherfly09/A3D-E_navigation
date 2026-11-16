#!/usr/bin/env python3
"""Print "state|mode" of the last CSV row (mode only if an escape CSV exists)."""
import csv
import os
import sys

run_dir = sys.argv[1]


def last_field(path, field):
    try:
        rows = list(csv.DictReader(open(path, newline="")))
    except Exception:
        return ""
    if not rows:
        return ""
    return (rows[-1].get(field) or "").strip()


state = last_field(os.path.join(run_dir, "run.csv"), "state")
mode = last_field(os.path.join(run_dir, "escape.csv"), "mode")
print(f"{state}|{mode}")
