#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24 parallel batch runner (user-authorised 2026-12-13 20:00).

Same frozen plan (order.json) and per-cell protocol as t24_batch.py, but up to K
cells run concurrently (each cell keeps its own sim process, IGN_PARTITION and
ROS_DOMAIN_ID). Dispatch order follows order.json; completion order may differ.
Per-cell RTF is recorded; ENV_JITTER rule (v0.3 sec.9b) still applies.

Usage: t24_batch_parallel.py --outdir ~/d11_runs/main --jobs 3 [--duration 400]
"""
import argparse
import csv
import json
import os
import shutil
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

RUNNER = "/mnt/d/Dev/Projects/A3D-E/_cache/t24_run.sh"


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--outdir", required=True)
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--duration", type=float, default=400.0)
    parser.add_argument("--worlds", default="",
                        help="optional comma list of worlds to include (others skipped)")
    args = parser.parse_args(argv)
    outdir = os.path.expanduser(args.outdir)
    plan_path = os.path.join(outdir, "order.json")
    plan = json.load(open(plan_path, encoding="utf-8"))["plan"]
    index_path = os.path.join(outdir, "data_index.csv")
    fields = ["order_index", "world", "method", "pair", "seed", "attempt", "status",
              "success_truth", "final_dist_truth", "collision_proxy", "rtf", "wall_s",
              "duration_s", "started_at"]
    lock = threading.Lock()
    slot_lock = threading.Lock()
    free_slots = list(range(1, max(1, args.jobs) + 1))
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

    pending = [c for c in plan
               if (c["world"], c["method"], c["pair"], c["seed"]) not in done]
    if args.worlds:
        allowed = {w.strip() for w in args.worlds.split(",") if w.strip()}
        pending = [c for c in pending if c["world"] in allowed]
    print("plan: %d cells, pending %d, jobs %d" % (len(plan), len(pending), args.jobs), flush=True)

    def run_cell(cell, attempt, slot):
        cell_dir = os.path.join(outdir, "%s_%s_P%s_S%s" % (
            cell["world"], cell["method"], cell["pair"], cell["seed"]))
        if attempt > 1:
            cell_dir = cell_dir + "_retry%d" % attempt
        if os.path.isdir(cell_dir):
            shutil.rmtree(cell_dir)
        os.makedirs(cell_dir, exist_ok=True)
        started = time.strftime("%Y-%m-%dT%H:%M:%S")
        env = dict(os.environ, T24_ORDER=str(cell["order_index"]),
                   T24_DOMAIN_ID=str(40 + slot))
        print("[start #%d] %s %s P%s S%s" % (cell["order_index"], cell["world"],
                                            cell["method"], cell["pair"], cell["seed"]), flush=True)
        with open(os.path.join(cell_dir, "run.log"), "w", encoding="utf-8") as log:
            subprocess.run(["bash", RUNNER, cell["world"], cell["method"],
                            str(cell["pair"]), str(cell["seed"]), cell_dir,
                            str(int(args.duration))],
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
                rows_recorded = int(summary.get("recorder_rows") or 0)
                rtf_value = None
                try:
                    rtf_value = float(rtf) if rtf not in ("", None) else None
                except (TypeError, ValueError):
                    rtf_value = None
                # a low real-time factor means the cell did not exercise the full
                # 400 s budget in a healthy sim -> treat as technical fault (retry once)
                if rtf_value is None or rows_recorded < 1000 or rtf_value < 0.70:
                    status = "BAD_SUMMARY"
            except Exception:  # noqa: BLE001
                status = "BAD_SUMMARY"
        row = {"order_index": cell["order_index"], "world": cell["world"],
               "method": cell["method"], "pair": cell["pair"], "seed": cell["seed"],
               "attempt": attempt, "status": status, "success_truth": success,
               "final_dist_truth": dist, "collision_proxy": collision,
               "rtf": rtf, "wall_s": wall, "duration_s": args.duration,
               "started_at": started}
        with lock:
            rows[:] = [r for r in rows if int(r["order_index"]) != int(cell["order_index"])]
            rows.append(row)
            write_index()
        print("[done  #%d] %s %s P%s S%s -> %s success=%s dist=%s rtf=%s"
              % (cell["order_index"], cell["world"], cell["method"], cell["pair"],
                 cell["seed"], status, success, dist, rtf), flush=True)
        return row

    def worker(cell):
        with slot_lock:
            slot = free_slots.pop(0)
        try:
            # stagger starts so several Gazebo/Ogre processes do not initialise at once
            if slot > 1:
                time.sleep(20 * (slot - 1))
            row = run_cell(cell, 1, slot)
            if row["status"] in ("LEAK", "MISSING", "BAD_SUMMARY"):
                row = run_cell(cell, 2, slot)
        finally:
            with slot_lock:
                free_slots.append(slot)
        return row

    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        list(pool.map(worker, pending))
    print("batch done; index:", index_path, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
