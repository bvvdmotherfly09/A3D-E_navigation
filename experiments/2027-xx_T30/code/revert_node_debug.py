#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Revert a3d_node.py from the .bak_debug copy made by patch_node_debug.py."""
import os
import shutil

SRC = '/home/Villiers/a3d_ws/src/a3d_nav/a3d_nav/a3d_node.py'
BAK = SRC + '.bak_debug'
if not os.path.exists(BAK):
    print('no backup found; nothing to revert')
    raise SystemExit(1)
shutil.copy2(BAK, SRC)
print('reverted', SRC)
