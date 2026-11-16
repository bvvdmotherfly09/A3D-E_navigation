#!/usr/bin/env python3
"""Assemble runs/REPORT.md from every runs/<map>/<arm>[_tag]/ directory."""
import csv
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOL = 0.5


def rd(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def f(v, d=float("nan")):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


def meta(d):
    kv = {}
    p = os.path.join(d, "meta.txt")
    if os.path.exists(p):
        for line in open(p):
            if "=" in line:
                k, v = line.strip().split("=", 1)
                kv[k] = v
    return kv


def metrics(d):
    rows = rd(os.path.join(d, "run.csv"))
    out = {"dir": d, "name": os.path.basename(os.path.dirname(d)) + "/" + os.path.basename(d)}
    m = meta(d)
    out["stop"] = m.get("stop_reason", "")
    out["wall"] = m.get("wall_elapsed_s", "")
    out["seed"] = m.get("seed", "")
    out["spawn"] = m.get("spawn_z", "")
    if len(rows) < 2:
        out["error"] = "no data"
        return out
    t = [f(r["t"]) for r in rows]
    x = [f(r["x"]) for r in rows]
    y = [f(r["y"]) for r in rows]
    dist = [f(r["dist"]) for r in rows]
    states = [r.get("state", "") for r in rows]
    path = 0.0
    for k in range(1, len(x)):
        s = ((x[k] - x[k - 1]) ** 2 + (y[k] - y[k - 1]) ** 2) ** 0.5
        if s < 2.0:
            path += s
    first = next((k for k, v in enumerate(dist) if v <= TOL), None)
    out.update(
        rows=len(rows), dur=t[-1] - t[0], path=path,
        e_final=dist[-1], e_min=min(dist),
        t_first=(None if first is None else t[first] - t[0]),
        e_first=(None if first is None else dist[first]),
        state=states[-1],
        stall=sum(1 for s in states if s == "STALLED") / len(states),
        xy=(x[-1], y[-1]),
    )
    esc = rd(os.path.join(d, "escape.csv"))
    trans, prev = [], None
    for r in esc:
        mo = (r.get("mode") or "").strip()
        if mo != prev:
            trans.append((f(r.get("t")), mo))
            prev = mo
    out["esc_trans"] = trans
    out["esc_reason"] = next((r.get("reason", "") for r in esc if r.get("mode") == "ESCAPE"), "")
    out["mode_final"] = (esc[-1].get("mode") if esc else "") or ""

    # outcome / diagnosis
    outcome = states[-1]
    if out["mode_final"] == "ABORT":
        outcome = "ABORT"
    elif "ESCAPE" in [m for _, m in trans] and out["mode_final"] == "NAVIGATE":
        outcome = "ARRIVED" if states[-1] == "ARRIVED" else "back to NAVIGATE"
    out["outcome"] = outcome

    diag = []
    if path < 0.5 and out["dur"] > 20:
        diag.append("车体不动（规划器仍有输出）")
    # orbit check inside the ESCAPE window
    t_esc = next((t for t, m in trans if m == "ESCAPE"), None)
    t_abort = next((t for t, m in trans if m == "ABORT"), None)
    if t_esc is not None and t_abort is not None:
        w = [(xx, yy) for xx, yy, tt in zip(x, y, t) if t_esc <= tt <= t_abort]
        if len(w) > 100:
            cx = sum(p0 for p0, _ in w) / len(w)
            cy = sum(p1 for _, p1 in w) / len(w)
            rad = [((p0 - cx) ** 2 + (p1 - cy) ** 2) ** 0.5 for p0, p1 in w]
            mean_r = sum(rad) / len(rad)
            out["orbit_r"] = mean_r
            if mean_r < 2.0 and (t_abort - t_esc) > 60:
                diag.append(f"逃逸期以 {mean_r:.1f} m 半径原地绕圈")
    out["diag"] = "；".join(diag)
    return out


def main():
    dirs = sorted(glob.glob(os.path.join(HERE, "*", "*", "run.csv")))
    dirs = [os.path.dirname(p) for p in dirs]
    res = [metrics(d) for d in dirs]

    order = {"valley": 0, "concave": 1, "slalom": 2, "trap": 3}
    res.sort(key=lambda r: (order.get(r["name"].split("/")[0], 9), r["name"]))

    lines = []
    add = lines.append
    add("# Round-3 消融：A3D 基线 vs A3D-E（真值里程计 + 中途快照）\n")
    add("> 本文件里的图是本地产物（`runs/<map>/<arm>/figs/`，被 .gitignore 忽略）。"
        "重新生成：`MPLCONFIGDIR=$PWD/runs/.mplconfig python3 runs/make_figs.py <run_dir>`，"
        "然后 `python3 runs/make_report.py`。\n")
    add("口径：`/odom_true`、`use_odom_twist=false`、关闭 360° 启动自转、"
        "`drive_mode=angle`+`control_mode=direct`、`dump_every=250`（12.5 s 一个快照）。"
        "到达判定 `dist<=0.5 m`（首次）。时间均为仿真时间。\n")
    add("| 场景/策略 | 结果 | 路径 m | 时长 s | 首次到达 s | 首次误差 m | 末端误差 m | 最近 m | STALLED 占比 | ESCAPE→ABORT | 诊断 |")
    add("|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|")
    for r in res:
        if "error" in r:
            add(f"| {r['name']} | INVALID | — | — | — | — | — | — | — | — | {r.get('stop', '')} |")
            continue
        esc = "—"
        if r["esc_trans"]:
            seq = [f"{m}@{t:.0f}s" for t, m in r["esc_trans"] if m in ("ESCAPE", "ABORT")]
            esc = " → ".join(seq) if seq else "—"
        add("| {n} | {st} | {p:.2f} | {d:.0f} | {ta} | {ea} | {ef:.3f} | {em:.3f} | {sl:.0%} | {esc} | {stop} |".format(
            n=r["name"], st=("ARRIVED" if r["state"] == "ARRIVED" else r["state"]),
            p=r["path"], d=r["dur"],
            ta="—" if r["t_first"] is None else f"{r['t_first']:.0f}",
            ea="—" if r["e_first"] is None else f"{r['e_first']:.3f}",
            ef=r["e_final"], em=r["e_min"], sl=r["stall"], esc=esc,
            stop=r.get("diag") or r["stop"]))
    add("")

    for r in res:
        add(f"## {r['name']}\n")
        if "error" in r:
            add(f"- 数据无效：{r['error']}\n")
            continue
        add(f"- 结论 **{r.get('outcome', r['state'])}**" + (f"（{r['diag']}）" if r.get("diag") else ""))
        add(f"- 结束状态 **{r['state']}**，距目标 {r['e_final']:.3f} m（最近 {r['e_min']:.3f} m），"
            f"路径 {r['path']:.2f} m，{r['dur']:.0f} s，STALLED 占 {r['stall']:.0%}")
        add(f"- 末端位置 ({r['xy'][0]:.2f}, {r['xy'][1]:.2f})；stop=`{r['stop']}`，wall {r['wall']} s，seed={r['seed']}，spawn={r['spawn']}")
        if r["esc_trans"]:
            add("- 状态迁移：" + "，".join(f"{t:.0f}s→{m}" for t, m in r["esc_trans"]))
        if r.get("esc_reason"):
            add(f"- 逃逸触发原因：`{r['esc_reason']}`")
        for fig in ("timeline", "traj", "snapshots", "sectors"):
            p = os.path.join(r["dir"], "figs", f"{fig}.png")
            if os.path.exists(p):
                rel = os.path.relpath(p, HERE)
                add(f"\n![{fig}]({rel})\n")
        add("")

    out = os.path.join(HERE, "REPORT.md")
    with open(out, "w") as fh:
        fh.write("\n".join(lines))
    print(f"wrote {out} ({len(res)} runs)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
