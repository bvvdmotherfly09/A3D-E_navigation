#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Disable the A3D failure watchdog for D1 so both arms use the full T_max budget."""
p = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_run.sh'
t = open(p, encoding='utf-8').read()
if 'failure_watchdog:=false' not in t:
    assert '-p escape_enabled:=false' in t
    t = t.replace('-p escape_enabled:=false', '-p escape_enabled:=false -p failure_watchdog:=false')
    open(p, 'w', encoding='utf-8').write(t)
    print('watchdog disabled')
else:
    print('already disabled')
