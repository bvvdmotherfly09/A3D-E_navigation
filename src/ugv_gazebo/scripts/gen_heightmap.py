#!/usr/bin/env python3
"""Generate a Gazebo (gz-sim) heightmap terrain plus a simple texture.

The heightmap is an 8-bit grayscale PNG.  Gazebo maps 0..255 to the
vertical range given by <size> x y z </size> in the world SDF.

Example:
    ros2 run ugv_gazebo gen_heightmap.py --size 160 --pixels 256 \
        --height 4.0 --out heightmap.png --texture terrain_texture.png
"""

import argparse
import json
import os

import numpy as np
from PIL import Image


def _octave(size_px: int, grid: int, amp: float, rng: np.random.Generator) -> np.ndarray:
    """Smooth value noise: random grid upsampled with bicubic interpolation."""
    g = rng.random((grid, grid)).astype(np.float32)
    img = Image.fromarray(g, mode="F").resize((size_px, size_px), Image.BICUBIC)
    return np.asarray(img, dtype=np.float32) * amp


def make_terrain(size_m: float, pixels: int, height_m: float,
                 seed: int, flat_radius: float) -> tuple[np.ndarray, float]:
    # NOTE: Ogre2 requires a power-of-two heightmap width, hence --pixels 256.
    n = int(pixels)
    resolution = size_m / (n - 1)
    rng = np.random.default_rng(seed)

    # Broad rolling hills + medium undulations + fine roughness.
    h = (
        _octave(n, 4, 1.00, rng)
        + _octave(n, 9, 0.45, rng)
        + _octave(n, 24, 0.12, rng)
        + _octave(n, 70, 0.025, rng)
    )
    h -= h.min()
    h /= max(h.max(), 1e-6)
    h = h ** 1.15  # slightly flatten the valleys

    # Flatten a disc around the spawn point so the robot starts level.
    yy, xx = np.mgrid[0:n, 0:n]
    cx = cy = (n - 1) / 2.0
    dist = np.hypot(xx - cx, yy - cy) * resolution
    w = np.clip((dist - flat_radius) / max(flat_radius, 1e-6), 0.0, 1.0)
    w = w * w * (3.0 - 2.0 * w)  # smoothstep
    h_center = float(h[n // 2, n // 2])
    h = h_center * (1.0 - w) + h * w

    h = 0.15 + h * (height_m - 0.35)
    h = np.clip(h, 0.05, height_m)
    h_center_m = float(h[n // 2, n // 2])
    return h, h_center_m


def make_texture(n: int, seed: int) -> Image.Image:
    rng = np.random.default_rng(seed + 1000)
    base = rng.normal(0.0, 1.0, (n, n)).astype(np.float32)
    # Blur-ish by up/down sampling for large patches.
    patch = np.asarray(
        Image.fromarray(base, mode="F").resize((32, 32), Image.BICUBIC)
        .resize((n, n), Image.BICUBIC),
        dtype=np.float32,
    )
    fine = np.asarray(
        Image.fromarray(rng.normal(0.0, 1.0, (n, n)).astype(np.float32), mode="F")
        .resize((n, n), Image.BICUBIC),
        dtype=np.float32,
    )
    v = 0.55 * patch + 0.45 * fine
    v = (v - v.min()) / max(v.max() - v.min(), 1e-6)

    rgb = np.zeros((n, n, 3), dtype=np.float32)
    # dry grass (0.42, 0.44, 0.26) -> dirt (0.45, 0.36, 0.24)
    rgb[..., 0] = 0.30 + 0.20 * v
    rgb[..., 1] = 0.33 + 0.16 * v
    rgb[..., 2] = 0.18 + 0.10 * v
    speck = (rng.random((n, n)) > 0.985).astype(np.float32)
    rgb -= speck[..., None] * 0.08
    return Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8), mode="RGB")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", type=float, default=160.0, help="terrain side length [m]")
    parser.add_argument("--pixels", type=int, default=256,
                        help="heightmap width/height in pixels (power of two for Ogre2)")
    parser.add_argument("--height", type=float, default=4.0, help="vertical range [m]")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--flat-radius", type=float, default=4.0,
                        help="radius of the flattened spawn area [m]")
    parser.add_argument("--flat-base", action="store_true",
                        help="use a flat base terrain (hills only)")
    parser.add_argument("--hill", nargs=4, type=float, action="append",
                        metavar=("X", "Y", "HEIGHT", "SIGMA"),
                        help="add a Gaussian hill (can be repeated)")
    parser.add_argument("--out", default="heightmap.png")
    parser.add_argument("--texture", default="terrain_texture.png")
    args = parser.parse_args()

    h, h_center = make_terrain(args.size, args.pixels, args.height, args.seed,
                               args.flat_radius)

    if args.flat_base:
        h = np.full_like(h, 0.5)
        h_center = 0.5

    if args.hill:
        n = h.shape[0]
        res = args.size / (n - 1)
        yy, xx = np.mgrid[0:n, 0:n]
        xw = (xx - (n - 1) / 2.0) * res
        yw = -(yy - (n - 1) / 2.0) * res
        for cx, cy, hh, sig in args.hill:
            h = h + hh * np.exp(-((xw - cx) ** 2 + (yw - cy) ** 2) / (2.0 * sig ** 2))
        h = np.clip(h, 0.05, args.height - 0.05)
        # re-flatten the spawn disc after adding hills
        cx = cy = (n - 1) / 2.0
        dist = np.hypot(xx - cx, yy - cy) * res
        w = np.clip((dist - args.flat_radius) / max(args.flat_radius, 1e-6), 0.0, 1.0)
        w = w * w * (3.0 - 2.0 * w)
        h = float(h[n // 2, n // 2]) * (1.0 - w) + h * w
        h_center = float(h[n // 2, n // 2])

    gray = np.clip(np.round(h / args.height * 255.0), 1, 255).astype(np.uint8)
    Image.fromarray(gray, mode="L").save(args.out)
    make_texture(512, args.seed).save(args.texture)

    stats = {
        "size_m": args.size,
        "resolution_m": round(args.size / (args.pixels - 1), 4),
        "height_range_m": args.height,
        "spawn_height_m": round(h_center, 3),
        "min_m": round(float(h.min()), 3),
        "max_m": round(float(h.max()), 3),
        "pixels": gray.shape[0],
    }
    print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    main()
