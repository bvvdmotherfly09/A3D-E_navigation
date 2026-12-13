#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24b: generic heightmap-terrain pair generator + Q7 terrain statistics.

Builds a 0.10 m occupancy/slope grid from a heightmap image, then picks start/goal
pairs whose *shortest traversable path* falls in a requested length band.

Usage:
  t24b_pairs.py --world rubicon --heightmap <png> --size 37.5 37.5 5.0 \
      --edge-start 17.2 --edge-goal 17.5 --pairs 6 --path-min 30 --path-max 50 \
      --short-pairs 2 --short-min 20 --short-max 30 --out <json>
"""

import argparse
import json
import math
import os
import sys
from collections import deque

import numpy as np
from PIL import Image


def load_height(path, size_z):
    image = Image.open(path)
    arr = np.array(image).astype(np.float64)
    if arr.ndim == 3:
        arr = arr[:, :, 0]
    scale = 65535.0 if arr.max() > 255 else 255.0
    return arr / scale * size_z


def dilate(blocked, radius_cells):
    height, width = blocked.shape
    out = blocked.copy()
    pad = int(math.ceil(radius_cells))
    for dy in range(-pad, pad + 1):
        for dx in range(-pad, pad + 1):
            if dx * dx + dy * dy > radius_cells * radius_cells:
                continue
            y0, y1 = max(0, -dy), min(height, height - dy)
            x0, x1 = max(0, -dx), min(width, width - dx)
            out[y0:y1, x0:x1] |= blocked[y0 + dy:y1 + dy, x0 + dx:x1 + dx]
    return out


def bfs(blocked, start):
    height, width = blocked.shape
    dist = np.full((height, width), np.inf)
    dist[start] = 0.0
    queue = deque([start])
    sqrt2 = math.sqrt(2)
    neighbours = ((1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
                  (1, 1, sqrt2), (1, -1, sqrt2), (-1, 1, sqrt2), (-1, -1, sqrt2))
    while queue:
        y, x = queue.popleft()
        d0 = dist[y, x]
        for dy, dx, weight in neighbours:
            ny, nx = y + dy, x + dx
            if 0 <= ny < height and 0 <= nx < width and not blocked[ny, nx]:
                if d0 + weight < dist[ny, nx] - 1e-9:
                    dist[ny, nx] = d0 + weight
                    queue.append((ny, nx))
    return dist


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--world", required=True)
    parser.add_argument("--heightmap", required=True)
    parser.add_argument("--size", nargs=3, type=float, required=True,
                        metavar=("SIZE_X", "SIZE_Y", "SIZE_Z"))
    parser.add_argument("--edge-start", type=float, default=17.2)
    parser.add_argument("--edge-goal", type=float, default=17.5)
    parser.add_argument("--res", type=float, default=0.10)
    parser.add_argument("--max-slope", type=float, default=20.0)
    parser.add_argument("--start-clear", type=float, default=0.75)
    parser.add_argument("--goal-clear", type=float, default=0.45)
    parser.add_argument("--endpoint-slope-max", type=float, default=10.0,
                        help="slope constraint at start/goal cells (deg)")
    parser.add_argument("--pairs", type=int, default=6)
    parser.add_argument("--path-min", type=float, default=30.0)
    parser.add_argument("--path-max", type=float, default=50.0)
    parser.add_argument("--short-pairs", type=int, default=2)
    parser.add_argument("--short-min", type=float, default=20.0)
    parser.add_argument("--short-max", type=float, default=30.0)
    parser.add_argument("--min-separation", type=float, default=2.0)
    parser.add_argument("--max-ratio", type=float, default=None,
                        help="reject pairs whose path/straight ratio exceeds this")
    parser.add_argument("--model-sdf", default=None,
                        help="optional model.sdf whose collision mesh origins are excluded as props")
    parser.add_argument("--prop-radius", type=float, default=1.5)
    parser.add_argument("--seed", type=int, default=20261213)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)

    size_x, size_y, size_z = args.size
    z = load_height(args.heightmap, size_z)
    height, width = z.shape
    dx, dy = size_x / width, size_y / height
    grad_x, grad_y = np.gradient(z, dx, dy)
    slope = np.degrees(np.arctan(np.hypot(grad_x, grad_y)))
    traversable = slope <= args.max_slope

    res = args.res
    cells_y, cells_x = int(size_y / res), int(size_x / res)
    ys = ((np.arange(cells_y) + 0.5) / cells_y * height).astype(int).clip(0, height - 1)
    xs = ((np.arange(cells_x) + 0.5) / cells_x * width).astype(int).clip(0, width - 1)
    blocked = ~traversable[np.ix_(ys, xs)]
    blocked = blocked[::-1, :]

    props_excluded = 0
    if args.model_sdf:
        import xml.etree.ElementTree as ET
        root = ET.parse(args.model_sdf).getroot()
        model = root if root.tag == "model" else root.find("model")
        positions = []
        for link in model.findall("link"):
            for collision in link.findall("collision"):
                pose = collision.find("pose")
                if pose is None or not (pose.text or "").strip():
                    continue
                values = [float(v) for v in pose.text.split()]
                if len(values) >= 3:
                    positions.append((values[0], values[1]))
        radius_cells = int(args.prop_radius / res)
        for px, py in positions:
            cx = int((px + size_x / 2) / res)
            cy = int((py + size_y / 2) / res)
            y0, y1 = max(0, cy - radius_cells), min(cells_y, cy + radius_cells + 1)
            x0, x1 = max(0, cx - radius_cells), min(cells_x, cx + radius_cells + 1)
            if y0 >= y1 or x0 >= x1:
                continue
            yy, xx = np.ogrid[y0:y1, x0:x1]
            blocked[y0:y1, x0:x1] |= (yy - cy) ** 2 + (xx - cx) ** 2 <= radius_cells ** 2
        props_excluded = len(positions)

    start_free = ~dilate(blocked, args.start_clear / res)
    goal_free = ~dilate(blocked, args.goal_clear / res)

    def inside(iy, ix, edge):
        x = -size_x / 2 + (ix + 0.5) * res
        y = -size_y / 2 + (iy + 0.5) * res
        return abs(x) <= edge and abs(y) <= edge

    def cell2m(iy, ix):
        return (round(-size_x / 2 + (ix + 0.5) * res, 2),
                round(-size_y / 2 + (iy + 0.5) * res, 2))

    def slope_at(x, y):
        ix = int(round((x + size_x / 2) / size_x * (width - 1)))
        iy = int(round((size_y / 2 - y) / size_y * (height - 1)))
        ix = max(0, min(width - 1, ix))
        iy = max(0, min(height - 1, iy))
        return float(slope[iy, ix])

    start_cells = [(iy, ix) for iy, ix in zip(*np.where(start_free))
                   if inside(iy, ix, args.edge_start)]
    goal_cells = [(iy, ix) for iy, ix in zip(*np.where(goal_free))
                  if inside(iy, ix, args.edge_goal)]

    rng = np.random.RandomState(args.seed)
    rng.shuffle(start_cells)
    rng.shuffle(goal_cells)
    starts = start_cells[:80]
    goals = goal_cells[::max(1, len(goal_cells) // 800)]

    def collect(path_min, path_max):
        found = []
        for s in starts:
            dist = bfs(blocked, s)
            sx, sy = cell2m(*s)
            for g in goals:
                pl = dist[g]
                if not np.isfinite(pl):
                    continue
                plm = float(pl) * res
                if not (path_min <= plm <= path_max):
                    continue
                gx2, gy2 = cell2m(*g)
                euclid = math.hypot(gx2 - sx, gy2 - sy)
                if euclid < 5.0 or euclid > path_max:
                    continue
                if plm / euclid < 1.05:
                    continue
                if args.max_ratio is not None and plm / euclid > args.max_ratio:
                    continue
                if slope_at(sx, sy) > args.endpoint_slope_max:
                    continue
                if slope_at(gx2, gy2) > args.endpoint_slope_max:
                    continue
                found.append({
                    "start": [sx, sy], "goal": [gx2, gy2],
                    "euclid": round(euclid, 2), "path_len": round(plm, 2),
                    "ratio": round(plm / euclid, 2),
                    "slope_start": round(slope_at(sx, sy), 1),
                    "slope_goal": round(slope_at(gx2, gy2), 1),
                })
        return found

    long_candidates = collect(args.path_min, args.path_max)
    short_candidates = collect(args.short_min, args.short_max) if args.short_pairs else []

    picks = []

    def far_enough(candidate):
        for picked in picks:
            if (math.hypot(candidate["start"][0] - picked["start"][0],
                           candidate["start"][1] - picked["start"][1]) <= args.min_separation
                    or math.hypot(candidate["goal"][0] - picked["goal"][0],
                                  candidate["goal"][1] - picked["goal"][1]) <= args.min_separation):
                return False
        return True

    def pick_from(candidates, count):
        if not candidates:
            return 0
        ordered = sorted(candidates, key=lambda c: c["path_len"])
        step = max(1, len(ordered) // max(count * 4, 1))
        taken = 0
        for index in range(0, len(ordered), step):
            if taken >= count:
                break
            if far_enough(ordered[index]):
                picks.append(ordered[index])
                taken += 1
        for candidate in ordered:
            if taken >= count:
                break
            if far_enough(candidate):
                picks.append(candidate)
                taken += 1
        return taken

    n_long_target = args.pairs - args.short_pairs
    n_long = pick_from(long_candidates, n_long_target)
    n_short = pick_from(short_candidates, args.short_pairs) if short_candidates else 0

    result = {
        "world": args.world,
        "heightmap": args.heightmap,
        "image_size": [int(width), int(height)],
        "world_size_m": [size_x, size_y, size_z],
        "elev_range_m": [round(float(z.min()), 2), round(float(z.max()), 2)],
        "slope_p50_p90_p99_max": [round(float(np.percentile(slope, p)), 1)
                                  for p in (50, 90, 99, 100)],
        "q7_slope_p90_ge_15": bool(np.percentile(slope, 90) >= 15.0),
        "q7_traversable_frac": round(float(traversable.mean()), 3),
        "traversable_frac": round(float(traversable.mean()), 3),
        "start_free_frac": round(len(start_cells) / float(cells_x * cells_y), 3),
        "goal_free_frac": round(len(goal_cells) / float(cells_x * cells_y), 3),
        "n_long_candidates": len(long_candidates),
        "n_short_candidates": len(short_candidates),
        "n_props_excluded": props_excluded,
        "picked_long": n_long,
        "picked_short": n_short,
        "pairs": picks,
        "params": {
            "res_m": res, "max_slope_deg": args.max_slope,
            "start_clear_m": args.start_clear, "goal_clear_m": args.goal_clear,
            "edge_start_m": args.edge_start, "edge_goal_m": args.edge_goal,
            "endpoint_slope_max_deg": args.endpoint_slope_max,
            "path_long_m": [args.path_min, args.path_max],
            "path_short_m": [args.short_min, args.short_max],
            "pairs": args.pairs, "short_pairs": args.short_pairs, "seed": args.seed,
        },
    }
    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
    print("saved", args.out)
    print("slope p50/p90/p99/max:", result["slope_p50_p90_p99_max"],
          "trav frac:", result["traversable_frac"])
    print("candidates long/short:", len(long_candidates), len(short_candidates),
          "picked:", n_long, n_short)
    for index, pair in enumerate(picks, 1):
        print("P%d" % index, pair)
    if len(picks) < args.pairs:
        print("WARN: only %d/%d pairs found" % (len(picks), args.pairs), file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
