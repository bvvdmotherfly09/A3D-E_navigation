#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24 archive helper: package the run tree into the repository with hashes.

Creates experiments/2027-xx_D11/runs/<world>/<pair>_<method>_s<seed>/ copies
(only run.csv / events.csv / summary.json / world.sdf / node.log / nav2.log),
a top-level data_index.csv and SHA256SUMS, and prints totals.

Usage: t24_archive.py --runs ~/d11_runs/main \
        --dest /mnt/d/Dev/Projects/A3D-E/worktrees/d1-t30/experiments/2027-xx_D11
"""
import argparse
import csv
import hashlib
import os
import shutil
import sys

KEEP = ("run.csv", "events.csv", "summary.json", "world.sdf", "node.log", "nav2.log",
        "leak.flag")


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", required=True)
    parser.add_argument("--dest", required=True)
    parser.add_argument("--index-only", action="store_true")
    args = parser.parse_args(argv)
    runs = os.path.expanduser(args.runs)
    dest = os.path.expanduser(args.dest)
    runs_dest = os.path.join(dest, "runs")
    os.makedirs(runs_dest, exist_ok=True)

    index_src = os.path.join(runs, "data_index.csv")
    index_dst = os.path.join(dest, "data_index.csv")
    if os.path.isfile(index_src):
        shutil.copyfile(index_src, index_dst)

    cells = [name for name in sorted(os.listdir(runs))
             if os.path.isdir(os.path.join(runs, name)) and "_P" in name]
    copied = 0
    for name in cells:
        parts = name.split("_")
        world = parts[0]
        out_dir = os.path.join(runs_dest, world, name)
        if os.path.isdir(out_dir):
            shutil.rmtree(out_dir)
        os.makedirs(out_dir, exist_ok=True)
        for item in KEEP:
            source = os.path.join(runs, name, item)
            if os.path.isfile(source):
                shutil.copyfile(source, os.path.join(out_dir, item))
        copied += 1

    sums_path = os.path.join(dest, "SHA256SUMS")
    with open(sums_path, "w", encoding="utf-8") as sums:
        for root, _dirs, files in os.walk(runs_dest):
            for name in sorted(files):
                path = os.path.join(root, name)
                sums.write("%s  %s\n" % (sha256(path), os.path.relpath(path, dest)))
        if os.path.isfile(index_dst):
            sums.write("%s  data_index.csv\n" % sha256(index_dst))
    total = sum(len(files) for _root, _dirs, files in os.walk(runs_dest))
    print("archived %d cells, %d files -> %s" % (copied, total, runs_dest))
    print("index:", index_dst, "sums:", sums_path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
