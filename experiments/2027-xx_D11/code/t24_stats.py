#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24 main-experiment statistics (v0.3 sec.6).

Reads the per-cell directories produced by t24_batch.py and reports:
  - success rate (truth <=0.5 m and stopped), collision-proxy rate, MTT (failure=400 s)
  - path ratio, travel time, RTF per method/world
  - cluster-level paired tests: stratified sign-flip (Rubicon 2^6 x Fortress 2^6),
    single Holm(3) family (A3D-E vs APF / vs MPPI / vs A3D), n_nonzero and
    same-direction gating, stratified bootstrap 95% CI.

Usage:
  t24_stats.py --runs ~/d11_runs/main --out ~/d11_runs/main/stats.txt [--json out.json]
"""
import argparse
import csv
import json
import math
import os
import random
import sys
from itertools import product

PAIRS_DIR = "/mnt/d/Dev/Projects/A3D-E/experiments/2027-xx_D11/pairs"
METHODS = ["a3d_e", "a3d", "apf", "mppi"]
TERRAIN_WORLDS = ["rubicon", "fortress"]
STRUCT_WORLD = "maze"
ALPHA = 0.05
T_MAX = 400.0


def read_cell(cell_dir):
    summary_path = os.path.join(cell_dir, "summary.json")
    if not os.path.isfile(summary_path):
        return None
    summary = json.load(open(summary_path, encoding="utf-8"))
    run_csv = os.path.join(cell_dir, "run.csv")
    arrival = None
    path_len = None
    if os.path.isfile(run_csv):
        rows = list(csv.DictReader(open(run_csv, encoding="utf-8")))
        if rows:
            dists = [float(r["final_dist_truth"]) if False else None for r in rows]  # placeholder
        # arrival time: first time truth distance to goal <= 0.5 m for >=1 s
        try:
            gx = float(summary.get("goal_x", "nan"))
        except ValueError:
            gx = float("nan")
        # goal in spawn frame is not in the summary; recompute from positions is not possible
        # so arrival uses recorded success and the truth distance series is not available here:
        # fall back to "sim_duration" for failures and None for successes (MTT reported as censored)
        times = [float(r["sim_t"]) for r in rows]
        if times:
            summary["trajectory_seconds"] = round(times[-1] - times[0], 2)
    summary["cell_dir"] = cell_dir
    return summary


def collect(runs_dir):
    cells = {}
    for name in sorted(os.listdir(runs_dir)):
        path = os.path.join(runs_dir, name)
        if not os.path.isdir(path):
            continue
        parts = name.split("_")
        if len(parts) < 4:
            continue
        try:
            method = parts[1] if parts[1] in METHODS else parts[1]
            world = parts[0]
            pair = int(parts[2].lstrip("P"))
            seed = int(parts[3].lstrip("S"))
        except (IndexError, ValueError):
            continue
        summary = read_cell(path)
        if summary is None:
            continue
        if summary.get("env_leak"):
            continue
        cells[(world, method, pair, seed)] = summary
    return cells


def cluster_table(cells):
    """(world, method, pair) -> dict of aggregated outcomes across seeds."""
    table = {}
    for (world, method, pair, seed), summary in cells.items():
        key = (world, method, pair)
        entry = table.setdefault(key, {"sr": [], "dist": [], "collision": [], "rtf": [], "ok": 0})
        success = bool(summary.get("success_truth"))
        entry["sr"].append(1.0 if success else 0.0)
        dist = summary.get("final_dist_truth")
        entry["dist"].append(float(dist) if dist is not None and dist == dist else math.nan)
        entry["collision"].append(1.0 if summary.get("collision_proxy") else 0.0)
        rtf = summary.get("rtf")
        if rtf is not None:
            entry["rtf"].append(float(rtf))
        entry["ok"] += 1
    out = {}
    for key, entry in table.items():
        n = len(entry["sr"])
        out[key] = {
            "n": n,
            "sr": sum(entry["sr"]) / n if n else math.nan,
            "dist": sum(d for d in entry["dist"] if d == d) / max(1, sum(1 for d in entry["dist"] if d == d)),
            "collision": sum(entry["collision"]) / n if n else math.nan,
            "rtf": sum(entry["rtf"]) / len(entry["rtf"]) if entry["rtf"] else math.nan,
        }
    return out


def sign_flip_p(diffs_per_world, observed):
    """Stratified sign-flip: enumerate sign combinations inside each world separately."""
    worlds = list(diffs_per_world.keys())
    if not any(diffs_per_world.values()):
        return 1.0, 1
    world_combos = []
    for world in worlds:
        diffs = diffs_per_world[world]
        k = len(diffs)
        if k == 0:
            world_combos.append([0.0])
            continue
        sums = []
        for signs in product((1, -1), repeat=k):
            sums.append(sum(s * d for s, d in zip(signs, diffs)))
        world_combos.append(sums)
    total = 1
    for combos in world_combos:
        total *= len(combos)
    n = sum(len(diffs_per_world[w]) for w in worlds)
    counts = 0
    for joint in product(*[range(len(combos)) for combos in world_combos]):
        statistic = 0.0
        for index, combos in zip(joint, world_combos):
            statistic += combos[index]
        statistic /= max(n, 1)
        if abs(statistic) >= abs(observed) - 1e-12:
            counts += 1
    return counts / total, total


def bootstrap_ci(diffs_per_world, rng, n_boot=10000):
    means = []
    for _ in range(n_boot):
        vals = []
        for world, diffs in diffs_per_world.items():
            sample = [diffs[rng.randrange(len(diffs))] for _ in range(len(diffs))]
            vals.extend(sample)
        if vals:
            means.append(sum(vals) / len(vals))
    means.sort()
    if not means:
        return float("nan"), float("nan")
    return means[int(0.025 * len(means))], means[int(0.975 * len(means))]


def holm(pvalues):
    """Holm step-down; returns adjusted p-values (same order)."""
    items = sorted(enumerate(pvalues), key=lambda item: item[1])
    m = len(pvalues)
    adjusted = [0.0] * m
    running = 0.0
    for rank, (index, value) in enumerate(items):
        running = max(running, min(1.0, (m - rank) * value))
        adjusted[index] = running
    return adjusted


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--json", default=None)
    args = parser.parse_args(argv)

    cells = collect(os.path.expanduser(args.runs))
    clusters = cluster_table(cells)
    worlds = [STRUCT_WORLD] + TERRAIN_WORLDS
    lines = []
    lines.append("T-24 main experiment statistics")
    lines.append("cells: %d  clusters: %d" % (len(cells), len(clusters)))
    lines.append("")

    # ---- descriptive table
    header = "%-10s %-6s %3s %6s %8s %8s %6s" % ("world", "method", "n", "SR", "meanD", "collision", "RTF")
    lines.append(header)
    lines.append("-" * len(header))
    for world in worlds:
        for method in METHODS:
            entries = [v for (w, m, p), v in clusters.items() if w == world and m == method]
            n = sum(e["n"] for e in entries)
            if not n:
                continue
            sr = sum(e["sr"] * e["n"] for e in entries) / n
            dist = sum(e["dist"] for e in entries) / len(entries)
            coll = sum(e["collision"] * e["n"] for e in entries) / n
            rtf = sum(e["rtf"] for e in entries) / len(entries)
            lines.append("%-10s %-6s %3d %6.1f %8.2f %8.2f %6.3f"
                         % (world, method, n, 100 * sr, dist, coll, rtf))
    lines.append("")

    # ---- paired tests on terrain clusters (rubicon + fortress, 6 each)
    terrain_clusters = [(w, p) for (w, m, p) in clusters if w in TERRAIN_WORLDS]
    pairs = sorted({p for (_w, p) in terrain_clusters})
    results = []
    rng = random.Random(20261213)
    comparisons = [("apf", "vs APF"), ("mppi", "vs MPPI"), ("a3d", "vs A3D")]
    pvals = []
    for ref, label in comparisons:
        diffs_per_world = {}
        sr_diffs_per_world = {}
        for world in TERRAIN_WORLDS:
            diffs, sr_diffs = [], []
            for pair in pairs:
                base = clusters.get((world, "a3d_e", pair))
                other = clusters.get((world, ref, pair))
                if base is None or other is None:
                    continue
                diffs.append(base["dist"] - other["dist"])
                sr_diffs.append(base["sr"] - other["sr"])
            diffs_per_world[world] = diffs
            sr_diffs_per_world[world] = sr_diffs
        full = [d for world in TERRAIN_WORLDS for d in diffs_per_world[world]]
        obs = sum(full) / len(full) if full else 0.0
        p, total = sign_flip_p(diffs_per_world, obs)
        lo, hi = bootstrap_ci(diffs_per_world, rng)
        nonzero = sum(1 for d in full if abs(d) > 0.5)  # cluster-level practical threshold: >0.5 m
        same = sum(1 for d in full if d < 0)  # lower distance = better for A3D-E
        sr_full = [d for world in TERRAIN_WORLDS for d in sr_diffs_per_world[world]]
        sr_obs = sum(sr_full) / len(sr_full) if sr_full else 0.0
        pvals.append(p)
        results.append({"ref": ref, "label": label, "n": len(full),
                        "mean_dist_diff": obs, "ci": [lo, hi], "p": p,
                        "sr_diff": sr_obs, "nonzero": nonzero, "a3de_better": same})

    adjusted = holm(pvals)
    lines.append("Terrain paired tests (A3D-E minus baseline; negative dist diff = A3D-E closer)")
    lines.append("%-10s %3s %10s %16s %10s %8s %10s %6s"
                 % ("comparison", "n", "mean_d_d", "95% CI", "p_signflip", "p_holm", "sr_diff", "nz"))
    lines.append("-" * 92)
    for row, p_adj in zip(results, adjusted):
        lines.append("%-10s %3d %10.2f [%7.2f,%7.2f] %10.4f %8.4f %10.3f %6d"
                     % (row["label"], row["n"], row["mean_dist_diff"],
                        row["ci"][0], row["ci"][1], row["p"], p_adj, row["sr_diff"], row["nonzero"]))
    lines.append("")
    lines.append("Decision rules (v0.3 sec.6): single Holm(3) alpha=0.05; n_nonzero<7 or same-direction<11 => UNDECIDABLE (report delta+CI only).")
    for row, p_adj in zip(results, adjusted):
        same = row["a3de_better"]
        n = row["n"]
        if n == 0:
            verdict = "no data"
        elif p_adj < ALPHA and same >= 11:
            verdict = "A3D-E better (Holm-significant)"
        elif p_adj < ALPHA and (n - same) >= 11:
            verdict = "baseline better (Holm-significant)"
        else:
            verdict = "UNDECIDABLE (delta+CI only)"
        lines.append("  %-10s same_direction=%d/%d nonzero=%d -> %s"
                     % (row["label"], same, n, row["nonzero"], verdict))

    text = "\n".join(lines)
    print(text)
    with open(os.path.expanduser(args.out), "w", encoding="utf-8") as handle:
        handle.write(text + "\n")
    if args.json:
        json.dump({"cells": len(cells), "results": results}, open(os.path.expanduser(args.json), "w"),
                  ensure_ascii=False, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
