#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24 sequential batch driver.

Runs one t24_run.sh per (world, method, pair, seed) cell, sequentially (parallel
simulations caused frame loss during D1), collects summary.json into a
data_index.csv, and keeps per-cell directories.

Usage:
  t24_batch.py --outdir ~/d11_runs/pilot --duration 120 \
      --worlds rubicon --methods a3d_e,apf --pairs 1 --seeds 1
"""
import argparse
import csv
import json
import os
import subprocess
import sys
import time

RUNNER = "/mnt/d/Dev/Projects/A3D-E/_cache/t24_run.sh"


def parse_list(text):
    return [item.strip() for item in text.split(",") if item.strip()]


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--outdir", required=True)
    parser.add_argument("--worlds", default="maze,rubicon,fortress")
    parser.add_argument("--methods", default="a3d_e,a3d,apf,dwb,mppi")
    parser.add_argument("--pairs", default="1,2,3,4,5,6")
    parser.add_argument("--seeds", default="1,2,3")
    parser.add_argument("--duration", type=float, default=400.0)
    parser.add_argument("--only-missing", action="store_true")
    args = parser.parse_args(argv)

    outdir = os.path.expanduser(args.outdir)
    os.makedirs(outdir, exist_ok=True)
    index_path = os.path.join(outdir, "data_index.csv")
    fields = ["world", "method", "pair", "seed", "status", "final_dist_truth",
              "wall_s", "duration_s", "started_at"]
    rows = []
    if os.path.isfile(index_path):
        with open(index_path, newline="", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))

    done = {(r["world"], r["method"], int(r["pair"]), int(r["seed"])) for r in rows if r.get("status") == "OK"}

    cells = [(world, method, int(pair), int(seed))
             for world in parse_list(args.worlds)
             for method in parse_list(args.methods)
             for pair in parse_list(args.pairs)
             for seed in parse_list(args.seeds)]

    print("cells: %d (already OK: %d)" % (len(cells), len(done)), flush=True)
    for index, (world, method, pair, seed) in enumerate(cells, 1):
        key = (world, method, pair, seed)
        if args.only_missing and key in done:
            continue
        cell_dir = os.path.join(outdir, "%s_%s_P%d_S%d" % (world, method, pair, seed))
        if os.path.isdir(cell_dir):
            subprocess.run(["rm", "-rf", cell_dir], check=False)
        os.makedirs(cell_dir, exist_ok=True)
        log_path = os.path.join(cell_dir, "run.log")
        started = time.strftime("%Y-%m-%dT%H:%M:%S")
        print("[%d/%d] %s %s P%d S%d" % (index, len(cells), world, method, pair, seed), flush=True)
        t0 = time.time()
        with open(log_path, "w", encoding="utf-8") as log:
            result = subprocess.run(
                ["bash", RUNNER, world, method, str(pair), str(seed), cell_dir,
                 str(int(args.duration))],
                stdout=log, stderr=subprocess.STDOUT)
        elapsed = time.time() - t0
        summary_path = os.path.join(cell_dir, "summary.json")
        status = "MISSING"
        final_dist = ""
        wall = ""
        if os.path.isfile(summary_path):
            try:
                summary = json.load(open(summary_path, encoding="utf-8"))
                status = "OK"
                if summary.get("final_dist_truth") is not None:
                    final_dist = summary["final_dist_truth"]
                wall = summary.get("wall_s", "")
            except Exception:  # noqa: BLE001
                status = "BAD_SUMMARY"
        rows = [r for r in rows if (r["world"], r["method"], int(r["pair"]), int(r["seed"])) != key]
        rows.append({"world": world, "method": method, "pair": pair, "seed": seed,
                     "status": status, "final_dist_truth": final_dist,
                     "wall_s": wall, "duration_s": args.duration, "started_at": started})
        with open(index_path, "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for row in sorted(rows, key=lambda r: (r["world"], r["method"], int(r["pair"]), int(r["seed"]))):
                writer.writerow(row)
        print("    -> %s rc=%d elapsed=%.0fs dist=%s"
              % (status, result.returncode, elapsed, final_dist), flush=True)

    print("batch done; index:", index_path, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
