#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24 batch driver with the pre-registered execution order (v0.3 sec.9b).

Order: random.Random(20261213)
  1. shuffle worlds
  2. inside each world shuffle the (pair, seed) blocks
  3. inside each block run methods in the fixed rotation a3d_e -> a3d -> apf -> mppi
     (DWB, if enabled, runs as a separate appendix batch after the main table)
Every cell gets its own simulation process (strongest isolation); the order plan
is written to order.json and the cell index is passed to the runner as T24_ORDER.

Technical-fault retries (ENV_LEAK / crash) are allowed once per cell; the first
attempt is preserved as a RETRY record and both rows stay in data_index.csv.

Usage: t24_batch.py --outdir ~/d11_runs/main [--worlds ...] [--methods ...]
                    [--pairs ...] [--seeds ...] [--duration 400] [--only-missing]
"""
import argparse
import csv
import json
import os
import random
import shutil
import subprocess
import sys
import time

RUNNER = "/mnt/d/Dev/Projects/A3D-E/_cache/t24_run.sh"
PAIRS_DIR = "/mnt/d/Dev/Projects/A3D-E/experiments/2027-xx_D11/pairs"
ORDER_SEED = 20261213
METHOD_ORDER = ["a3d_e", "a3d", "apf", "mppi", "dwb"]


def pair_count(world):
    path = os.path.join(PAIRS_DIR, "%s_pairs.json" % world)
    with open(path, encoding="utf-8") as handle:
        return len(json.load(handle)["pairs"])


def parse_list(text):
    return [item.strip() for item in text.split(",") if item.strip()]


def build_plan(worlds, methods, pairs, seeds):
    rng = random.Random(ORDER_SEED)
    ordered_worlds = list(worlds)
    rng.shuffle(ordered_worlds)
    plan = []
    index = 0
    for world in ordered_worlds:
        available = pair_count(world)
        world_pairs = [p for p in pairs if p <= available]
        blocks = [(pair, seed) for pair in world_pairs for seed in seeds]
        rng.shuffle(blocks)
        for pair, seed in blocks:
            for method in [m for m in METHOD_ORDER if m in methods]:
                index += 1
                plan.append({"order_index": index, "world": world, "pair": pair,
                             "seed": seed, "method": method})
    return plan


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--outdir", required=True)
    parser.add_argument("--worlds", default="maze,rubicon,fortress")
    parser.add_argument("--methods", default="a3d_e,a3d,apf,mppi")
    parser.add_argument("--pairs", default="1,2,3,4,5,6")
    parser.add_argument("--seeds", default="1,2,3")
    parser.add_argument("--duration", type=float, default=400.0)
    parser.add_argument("--only-missing", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)

    outdir = os.path.expanduser(args.outdir)
    os.makedirs(outdir, exist_ok=True)
    worlds = parse_list(args.worlds)
    methods = parse_list(args.methods)
    pairs = [int(v) for v in parse_list(args.pairs)]
    seeds = [int(v) for v in parse_list(args.seeds)]
    plan = build_plan(worlds, methods, pairs, seeds)

    with open(os.path.join(outdir, "order.json"), "w", encoding="utf-8") as handle:
        json.dump({"order_seed": ORDER_SEED, "method_order": METHOD_ORDER,
                   "plan": plan}, handle, ensure_ascii=False, indent=2)
    print("plan: %d cells (order_seed=%d) -> %s" % (len(plan), ORDER_SEED, outdir), flush=True)
    if args.dry_run:
        for cell in plan[:12]:
            print(cell)
        return 0

    index_path = os.path.join(outdir, "data_index.csv")
    fields = ["order_index", "world", "method", "pair", "seed", "attempt", "status",
              "success_truth", "final_dist_truth", "collision_proxy", "rtf", "wall_s",
              "duration_s", "started_at"]
    rows = []
    if os.path.isfile(index_path):
        with open(index_path, newline="", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
    done = {(r["world"], r["method"], int(r["pair"]), int(r["seed"]))
            for r in rows if r.get("status") == "OK"}

    def write_index():
        with open(index_path, "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for row in sorted(rows, key=lambda r: int(r["order_index"])):
                writer.writerow(row)

    def run_cell(cell, attempt):
        cell_dir = os.path.join(outdir, "%s_%s_P%s_S%s" % (
            cell["world"], cell["method"], cell["pair"], cell["seed"]))
        if attempt == 1 and os.path.isdir(cell_dir):
            shutil.rmtree(cell_dir)
        if attempt > 1:
            cell_dir = cell_dir + "_retry%d" % attempt
            if os.path.isdir(cell_dir):
                shutil.rmtree(cell_dir)
        os.makedirs(cell_dir, exist_ok=True)
        started = time.strftime("%Y-%m-%dT%H:%M:%S")
        env = dict(os.environ, T24_ORDER=str(cell["order_index"]))
        log_path = os.path.join(cell_dir, "run.log")
        with open(log_path, "w", encoding="utf-8") as log:
            subprocess.run(["bash", RUNNER, cell["world"], cell["method"],
                            str(cell["pair"]), str(cell["seed"]), cell_dir,
                            str(int(args.duration))],
                           stdout=log, stderr=subprocess.STDOUT, env=env)
        summary_path = os.path.join(cell_dir, "summary.json")
        status, success, dist, collision, rtf, wall = "MISSING", "", "", "", "", ""
        if os.path.isfile(summary_path):
            try:
                summary = json.load(open(summary_path, encoding="utf-8"))
                status = "LEAK" if summary.get("env_leak") else "OK"
                success = summary.get("success_truth")
                dist = summary.get("final_dist_truth", "")
                collision = summary.get("collision_proxy")
                rtf = summary.get("rtf", "")
                wall = summary.get("wall_s", "")
            except Exception:  # noqa: BLE001
                status = "BAD_SUMMARY"
        row = {"order_index": cell["order_index"], "world": cell["world"],
               "method": cell["method"], "pair": cell["pair"], "seed": cell["seed"],
               "attempt": attempt, "status": status, "success_truth": success,
               "final_dist_truth": dist, "collision_proxy": collision,
               "rtf": rtf, "wall_s": wall, "duration_s": args.duration,
               "started_at": started}
        rows.append(row)
        write_index()
        return row

    for cell in plan:
        key = (cell["world"], cell["method"], cell["pair"], cell["seed"])
        if args.only_missing and key in done:
            continue
        if os.path.isfile(os.path.join(outdir, "STOP")):
            print("STOP flag present; aborting batch", flush=True)
            break
        print("[%d] %s %s P%d S%d" % (cell["order_index"], cell["world"],
                                       cell["method"], cell["pair"], cell["seed"]), flush=True)
        row = run_cell(cell, 1)
        if row["status"] in ("LEAK", "MISSING", "BAD_SUMMARY"):
            print("    technical fault (%s) -> one retry" % row["status"], flush=True)
            row = run_cell(cell, 2)
        print("    -> %s success=%s dist=%s" % (row["status"], row["success_truth"],
                                                row["final_dist_truth"]), flush=True)
    print("batch done; index:", index_path, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
