#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24b: rasterise a COLLADA (DAE) collision mesh into a height grid.

Outputs:
  <stem>_h16.png   16-bit height image (uncovered cells = 65535 sentinel)
  <stem>_meta.json bounds, resolution, coverage, slope statistics

Usage: t24b_mesh_height.py <dae> <out_stem> [--res 0.25] [--zmax 50]
"""

import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


def parse_mesh(path):
    tree = ET.parse(path)
    root = tree.getroot()
    scale = 1.0
    asset = root.find("c:asset", NS)
    if asset is not None:
        unit = asset.find("c:unit", NS)
        if unit is not None:
            try:
                scale = float(unit.get("meter", "1"))
            except ValueError:
                scale = 1.0
    vertices = []  # (x, y, z) in metres
    trigs = []
    for geom in root.iter("{%s}geometry" % NS["c"]):
        mesh = geom.find("c:mesh", NS)
        if mesh is None:
            continue
        sources = {}
        for source in mesh.findall("c:source", NS):
            arr = source.find("c:float_array", NS)
            if arr is None:
                continue
            acc = source.find("c:technique_common/c:accessor", NS)
            stride = int(acc.get("stride", "3")) if acc is not None else 3
            values = np.array([float(v) for v in arr.text.split()], dtype=np.float64)
            if values.size % stride:
                continue
            sources[source.get("id")] = values.reshape(-1, stride)
        vertex_source = None
        vertices_node = mesh.find("c:vertices", NS)
        if vertices_node is not None:
            for inp in vertices_node.findall("c:input", NS):
                if inp.get("semantic") == "POSITION":
                    vertex_source = inp.get("source", "").lstrip("#")
                    break
        if vertex_source is None or vertex_source not in sources:
            continue
        verts = sources[vertex_source][:, :3] * scale
        offset = len(vertices)
        vertices.extend(verts.tolist())
        for tri in mesh.findall("c:triangles", NS):
            p = tri.find("c:p", NS)
            if p is None or not (p.text or "").strip():
                continue
            idx = np.array([int(v) for v in p.text.split()], dtype=np.int64)
            n_inputs = len(tri.findall("c:input", NS))
            if n_inputs <= 0:
                n_inputs = 1
            idx = idx.reshape(-1, n_inputs)
            # POSITION input offset
            pos_offset = 0
            for inp in tri.findall("c:input", NS):
                if inp.get("semantic") == "VERTEX":
                    pos_offset = int(inp.get("offset", "0"))
                    break
            idx = idx[:, pos_offset] + offset
            trigs.append(idx.reshape(-1, 3))
    if not trigs:
        raise SystemExit("no triangles found in %s" % path)
    triangles = np.vstack(trigs)
    return np.array(vertices, dtype=np.float64), triangles


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("dae")
    parser.add_argument("out_stem")
    parser.add_argument("--res", type=float, default=0.25)
    parser.add_argument("--zmax", type=float, default=60.0)
    parser.add_argument("--normal-min", type=float, default=None,
                        help="keep only triangles whose |normal.z| >= this (floor filter)")
    args = parser.parse_args(argv)

    vertices, triangles = parse_mesh(args.dae)
    print("vertices", len(vertices), "triangles", len(triangles))

    if args.normal_min is not None:
        tri_v = vertices[triangles]
        edge1 = tri_v[:, 1] - tri_v[:, 0]
        edge2 = tri_v[:, 2] - tri_v[:, 0]
        normals = np.cross(edge1, edge2)
        norm = np.linalg.norm(normals, axis=1)
        keep = norm > 1e-12
        normals[keep] /= norm[keep, None]
        keep &= normals[:, 2] >= args.normal_min
        triangles = triangles[keep]
        print("floor filter kept", len(triangles), "triangles")

    vmin = vertices.min(axis=0)
    vmax = vertices.max(axis=0)
    print("bounds", np.round(vmin, 2).tolist(), np.round(vmax, 2).tolist())

    res = args.res
    nx = int(math.ceil((vmax[0] - vmin[0]) / res)) + 1
    ny = int(math.ceil((vmax[1] - vmin[1]) / res)) + 1
    height = np.full((ny, nx), -np.inf, dtype=np.float64)
    covered = np.zeros((ny, nx), dtype=bool)

    tri_v = vertices[triangles]  # (T, 3, 3)
    xs = vmin[0] + (np.arange(nx) + 0.5) * res
    ys = vmin[1] + (np.arange(ny) + 0.5) * res
    for tri in tri_v:
        x0, x1 = tri[:, 0].min(), tri[:, 0].max()
        y0, y1 = tri[:, 1].min(), tri[:, 1].max()
        ix0 = max(0, int((x0 - vmin[0]) / res))
        ix1 = min(nx - 1, int((x1 - vmin[0]) / res) + 1)
        iy0 = max(0, int((y0 - vmin[1]) / res))
        iy1 = min(ny - 1, int((y1 - vmin[1]) / res) + 1)
        if ix0 > ix1 or iy0 > iy1:
            continue
        (ax, ay, az), (bx, by, bz), (cx, cy, cz) = tri
        denom = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(denom) < 1e-12:
            continue
        gx = xs[ix0:ix1 + 1]
        gy = ys[iy0:iy1 + 1]
        gxx, gyy = np.meshgrid(gx, gy)
        w0 = ((by - cy) * (gxx - cx) + (cx - bx) * (gyy - cy)) / denom
        w1 = ((cy - ay) * (gxx - cx) + (ax - cx) * (gyy - cy)) / denom
        w2 = 1.0 - w0 - w1
        inside = (w0 >= -1e-9) & (w1 >= -1e-9) & (w2 >= -1e-9)
        if not inside.any():
            continue
        z = w0 * az + w1 * bz + w2 * cz
        sub = height[iy0:iy1 + 1, ix0:ix1 + 1]
        sub_covered = covered[iy0:iy1 + 1, ix0:ix1 + 1]
        update = inside & (z > sub)
        sub[update] = z[update]
        sub_covered |= inside

    covered_frac = float(covered.mean())
    heights = height[covered]
    print("grid", ny, nx, "res", res, "covered frac", round(covered_frac, 3),
          "elev range", round(float(heights.min()), 2), round(float(heights.max()), 2))

    # slope from the rasterised surface (only meaningful on covered cells)
    filled = height.copy()
    filled[~covered] = np.nan
    gy, gx = np.gradient(filled, res, res)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    finite_slope = slope[np.isfinite(slope)]
    p50, p90, p99 = [round(float(np.percentile(finite_slope, p)), 1) for p in (50, 90, 99)]
    print("slope p50/p90/p99:", p50, p90, p99)

    zmax = float(max(args.zmax, heights.max() + 1.0))
    h16 = np.where(covered, np.clip(height / zmax, 0.0, 1.0) * 65535.0, 65535.0)
    Image.fromarray(h16.astype(np.uint16)).save(args.out_stem + "_h16.png")

    meta = {
        "dae": args.dae,
        "vertices": int(len(vertices)),
        "triangles": int(len(triangles)),
        "bounds_min": [round(float(v), 3) for v in vmin],
        "bounds_max": [round(float(v), 3) for v in vmax],
        "grid": [int(ny), int(nx)],
        "res_m": res,
        "elev_min": round(float(heights.min()), 3),
        "elev_max": round(float(heights.max()), 3),
        "zmax_used": zmax,
        "coverage_frac": round(covered_frac, 4),
        "slope_p50_p90_p99": [p50, p90, p99],
        "q7_slope_p90_ge_15": bool(p90 >= 15.0),
    }
    with open(args.out_stem + "_meta.json", "w", encoding="utf-8") as handle:
        json.dump(meta, handle, ensure_ascii=False, indent=2)
    print("saved", args.out_stem + "_h16.png", args.out_stem + "_meta.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
