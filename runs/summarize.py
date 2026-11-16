#!/usr/bin/env python3
"""Summarise the round-2 ablation runs (runs/<map>/<arm>/).

Metrics follow the definition criticised in the review but with the *correct*
semantics, so the numbers can be read directly:
  * t_arrive   = first sim time with dist <= 0.5 m (None if never)
  * e_arrive   = dist at that instant
  * e_final    = dist at the last row
  * e_min      = min dist over the run
  * path       = sum |p_{k+1}-p_k| on the recorded (ground-truth) pose
  * duration   = t_last - t_first
"""
import csv
import json
import os
import sys

TOL = 0.5
MAPS = ["valley", "concave", "slalom", "trap"]
ARMS = ["a3d", "a3de"]


def read_csv(path):
    with open(path, newline="") as f:
        r = csv.DictReader(f)
        rows = [row for row in r]
    return rows


def fnum(v, default=float("nan")):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def metrics(run_dir):
    out = {"dir": run_dir}
    csv_path = os.path.join(run_dir, "run.csv")
    if not os.path.exists(csv_path):
        out["error"] = "no csv"
        return out
    rows = read_csv(csv_path)
    if len(rows) < 2:
        out["error"] = f"only {len(rows)} rows"
        return out

    t = [fnum(r["t"]) for r in rows]
    x = [fnum(r["x"]) for r in rows]
    y = [fnum(r["y"]) for r in rows]
    d = [fnum(r["dist"]) for r in rows]
    v = [fnum(r.get("v")) for r in rows]
    states = [r.get("state", "") for r in rows]

    path = 0.0
    jumps = 0
    for k in range(1, len(x)):
        step = ((x[k] - x[k - 1]) ** 2 + (y[k] - y[k - 1]) ** 2) ** 0.5
        if step > 2.0:          # teleport guard
            jumps += 1
            continue
        path += step

    first = next((i for i, dd in enumerate(d) if dd <= TOL), None)
    out.update(
        rows=len(rows),
        t0=round(t[0], 2),
        duration=round(t[-1] - t[0], 1),
        path_m=round(path, 2),
        jumps=jumps,
        e_final=round(d[-1], 3),
        e_min=round(min(d), 3),
        t_arrive=(None if first is None else round(t[first] - t[0], 1)),
        e_arrive=(None if first is None else round(d[first], 3)),
        state_final=states[-1],
        state_set=sorted(set(states)),
        mean_v=round(path / max(t[-1] - t[0], 1e-6), 3),
        max_x=round(max(x), 2),
        xy_final=(round(x[-1], 2), round(y[-1], 2)),
    )

    esc_path = os.path.join(run_dir, "escape.csv")
    if os.path.exists(esc_path):
        with open(esc_path, newline="") as f:
            esc = list(csv.DictReader(f))
        modes = [e.get("mode", "") for e in esc]
        out["escape_rows"] = len(esc)
        out["escape_entries"] = sum(
            1 for k in range(1, len(modes)) if modes[k] == "ESCAPE" and modes[k - 1] != "ESCAPE"
        )
        out["escape_modes"] = sorted(set(modes))
        out["escape_last"] = modes[-1] if modes else ""
    meta = os.path.join(run_dir, "meta.txt")
    if os.path.exists(meta):
        kv = {}
        for line in open(meta):
            if "=" in line:
                k, val = line.strip().split("=", 1)
                kv[k] = val
        out["wall_elapsed_s"] = kv.get("wall_elapsed_s")
        out["launch_rc"] = kv.get("launch_rc")
    return out


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..")
    results = {}
    for m in MAPS:
        for a in ARMS:
            d = os.path.join(root, "runs", m, a)
            results[f"{m}/{a}"] = metrics(d)

    hdr = ("| 场景 | 策略 | 路径 m | 时长 s | 首次到达 s | 首次误差 m | 末端误差 m | "
           "最近误差 m | 末端状态 | ESCAPE 次数 | 平均速度 m/s |")
    sep = "|" + "---|" * 11
    print(hdr)
    print(sep)
    for key, r in results.items():
        if "error" in r:
            print(f"| {key} | — | — | — | — | — | — | — | INVALID({r['error']}) | — | — |")
            continue
        print("| {k} | | {p} | {du} | {ta} | {ea} | {ef} | {em} | {sf} | {ne} | {mv} |".format(
            k=key, p=r["path_m"], du=r["duration"],
            ta="—" if r["t_arrive"] is None else r["t_arrive"],
            ea="—" if r["e_arrive"] is None else r["e_arrive"],
            ef=r["e_final"], em=r["e_min"], sf=r["state_final"],
            ne=r.get("escape_entries", "—"), mv=r["mean_v"]))

    out_json = os.path.join(root, "runs", "summary.json")
    with open(out_json, "w") as f:
        json.dump(results, f, indent=2, ensure_ascii=False)
    print(f"\nwrote {out_json}")


if __name__ == "__main__":
    main()
