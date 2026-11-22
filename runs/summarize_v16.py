#!/usr/bin/env python3
"""Summarise the outdoor obstacle suite (runs/ablation_v16.sh).

    python3 runs/summarize_v16.py            # markdown to stdout
    python3 runs/summarize_v16.py --write    # also write runs/v16_summary.md
"""
import argparse
import csv
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOL = 0.5


def f(v, d=float("nan")):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


def load(world, tag):
    d = os.path.join(HERE, world, tag)
    p = os.path.join(d, "run.csv")
    if not os.path.isfile(p):
        return None
    rows = list(csv.DictReader(open(p)))
    if len(rows) < 2:
        return None
    dist = [f(r["dist"]) for r in rows]
    t = [f(r["t"]) for r in rows]
    first = next((k for k, v in enumerate(dist) if v <= TOL), None)
    meta = {}
    mp = os.path.join(d, "meta.txt")
    if os.path.isfile(mp):
        for line in open(mp):
            if "=" in line:
                k, v = line.strip().split("=", 1)
                meta[k] = v
    return dict(state=rows[-1]["state"], dist=dist[-1], first=first,
                t_arr=(None if first is None else t[first] - t[0]),
                goal=(f(meta.get("goal_x")), f(meta.get("goal_y"))),
                stop=meta.get("stop_reason", ""), wall=meta.get("wall_elapsed_s", ""))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", action="store_true")
    args = ap.parse_args()
    with open(os.path.join(HERE, "obstacle_tasks.json")) as fh:
        spec = json.load(fh)
    worlds = list(spec["tasks"])

    lines = ["| world | task | goal | arm | arrived | mean t_arr [s] | mean e_final [m] |",
             "|---|---|---|---:|---:|---:|---:|"]
    tot = {"a3d": [0, 0], "a3de": [0, 0]}
    per_world = {}
    for w in worlds:
        for ti, (gx, gy) in enumerate(spec["tasks"][w]):
            for arm in ("a3d", "a3de"):
                runs = []
                for r in range(1, 5):
                    s = load(w, f"{arm}_t{ti + 1}r{r}")
                    if s:
                        runs.append(s)
                if not runs:
                    continue
                n_ok = sum(1 for s in runs if s["first"] is not None)
                ts = [s["t_arr"] for s in runs if s["first"] is not None]
                es = [s["dist"] for s in runs]
                tot[arm][0] += n_ok
                tot[arm][1] += len(runs)
                per_world.setdefault((w, arm), []).extend(runs)
                lines.append("| {} | {} | ({:.0f}, {:.0f}) | {} | {}/{} | {} | {:.2f} |".format(
                    w.replace("obst_", ""), "AB"[ti], gx, gy, arm.upper(), n_ok, len(runs),
                    "—" if not ts else f"{sum(ts) / len(ts):.0f}",
                    sum(es) / len(es)))
    lines.append("")
    lines.append(f"**total**: A3D {tot['a3d'][0]}/{tot['a3d'][1]}, "
                 f"A3D-E {tot['a3de'][0]}/{tot['a3de'][1]}")
    lines.append("")
    lines.append("| world | A3D arrived | A3D-E arrived |")
    lines.append("|---|---:|---:|")
    for w in worlds:
        row = [w.replace("obst_", "")]
        for arm in ("a3d", "a3de"):
            rs = per_world.get((w, arm), [])
            row.append(f"{sum(1 for s in rs if s['first'] is not None)}/{len(rs)}")
        lines.append("| {} | {} | {} |".format(*row))

    text = "\n".join(lines)
    print(text)
    if args.write:
        out = os.path.join(HERE, "v16_summary.md")
        with open(out, "w") as fh:
            fh.write("# V1.6 outdoor obstacle suite\n\n" + text + "\n")
        print(f"\nwrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
