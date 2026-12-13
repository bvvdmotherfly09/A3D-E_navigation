#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24 post-batch repair: re-run cells whose summary is incomplete.

A cell counts as bad when status != OK, or RTF is empty/None, or the recorder has
too few rows (a sim that never started). Bad cells are re-run **sequentially**
with the original runner and the index row is replaced with attempt=2 (the first
record is kept in the log file of the failed attempt's directory).

Usage: t24_rerun_bad.py --outdir ~/d11_runs/main [--duration 400] [--dry-run]
"""
import argparse
import csv
import json
import os
import shutil
import subprocess
import sys
import time

RUNNER = "/mnt/d/Dev/Projects/A3D-E/_cache/t24_run.sh"
FIELDS = ["order_index", "world", "method", "pair", "seed", "attempt", "status",
          "success_truth", "final_dist_truth", "collision_proxy", "rtf", "wall_s",
          "duration_s", "started_at"]


def is_bad(row):
    if row.get("status") != "OK":
        return True
    rtf = row.get("rtf", "")
    if rtf in ("", "None"):
        return True
    try:
        value = float(rtf)
    except ValueError:
        return True
    return value <= 0.0 or value < 0.5  # ENV_JITTER threshold (v0.3 sec.9b)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--outdir", required=True)
    parser.add_argument("--duration", type=float, default=400.0)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    outdir = os.path.expanduser(args.outdir)
    index_path = os.path.join(outdir, "data_index.csv")
    rows = list(csv.DictReader(open(index_path, encoding="utf-8")))
    bad = [r for r in rows if is_bad(r)]
    print("cells: %d  bad: %d" % (len(rows), len(bad)), flush=True)
    for row in bad:
        print("  bad #%s %s %s P%s S%s status=%s rtf=%s"
              % (row["order_index"], row["world"], row["method"],
                 row["pair"], row["seed"], row["status"], row["rtf"]), flush=True)
    if args.dry_run or not bad:
        return 0

    for row in bad:
        cell_dir = os.path.join(outdir, "%s_%s_P%s_S%s" % (
            row["world"], row["method"], row["pair"], row["seed"]))
        if os.path.isdir(cell_dir):
            archive = cell_dir + "_failed_attempt1"
            if os.path.isdir(archive):
                shutil.rmtree(archive)
            shutil.copytree(cell_dir, archive)
        os.makedirs(cell_dir, exist_ok=True)
        env = dict(os.environ, T24_ORDER=str(row["order_index"]))
        started = time.strftime("%Y-%m-%dT%H:%M:%S")
        print("[rerun #%s] %s %s P%s S%s" % (row["order_index"], row["world"],
                                             row["method"], row["pair"], row["seed"]), flush=True)
        with open(os.path.join(cell_dir, "run.log"), "w", encoding="utf-8") as log:
            subprocess.run(["bash", RUNNER, row["world"], row["method"], str(row["pair"]),
                            str(row["seed"]), cell_dir, str(int(args.duration))],
                           stdout=log, stderr=subprocess.STDOUT, env=env)
        status, success, dist, collision, rtf, wall = "MISSING", "", "", "", "", ""
        summary_path = os.path.join(cell_dir, "summary.json")
        if os.path.isfile(summary_path):
            try:
                summary = json.load(open(summary_path, encoding="utf-8"))
                status = "LEAK" if summary.get("env_leak") else "OK"
                success = summary.get("success_truth", "")
                dist = summary.get("final_dist_truth", "")
                collision = summary.get("collision_proxy", "")
                rtf = summary.get("rtf", "")
                wall = summary.get("wall_s", "")
            except Exception:  # noqa: BLE001
                status = "BAD_SUMMARY"
        row.update({"attempt": 2, "status": status, "success_truth": success,
                    "final_dist_truth": dist, "collision_proxy": collision,
                    "rtf": rtf, "wall_s": wall, "started_at": started})
        with open(index_path, "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=FIELDS)
            writer.writeheader()
            for item in sorted(rows, key=lambda r: int(r["order_index"])):
                writer.writerow(item)
        print("  -> %s success=%s dist=%s rtf=%s" % (status, success, dist, rtf), flush=True)
    remaining = sum(1 for r in rows if is_bad(r))
    print("remaining bad after repair: %d" % remaining, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
