"""Query-only 2.5D view over FAST-LIO's 15 m local map.

This replaces the old ``LocalMap`` (which owned a rolling 2.5D grid, a pose
predictor and a height ICP).  The map itself now lives in FAST-LIO's ikd-Tree;
this class is only a temporary raster view used by the A3D-E point sampler to
ask "is this (x, y) free, and how steep is it there?".  It performs no
registration and keeps no state between calls.
"""
from __future__ import annotations

import numpy as np


class SurfaceView:
    def __init__(self, xyz: np.ndarray, res: float = 0.20) -> None:
        self.res = float(res)
        pts = np.asarray(xyz, dtype=float)
        if pts.size:
            pts = pts[np.isfinite(pts).all(axis=1)]
        if pts.shape[0] < 10:
            self.ok = np.zeros((1, 1), dtype=bool)
            self.height = np.zeros((1, 1))
            self.gx = np.zeros((1, 1))
            self.gy = np.zeros((1, 1))
            self.ix0 = self.iy0 = 0
            return

        ix = np.rint(pts[:, 0] / self.res).astype(np.int64)
        iy = np.rint(pts[:, 1] / self.res).astype(np.int64)
        self.ix0 = int(ix.min()) - 1
        self.iy0 = int(iy.min()) - 1
        nx = int(ix.max()) - self.ix0 + 2
        ny = int(iy.max()) - self.iy0 + 2

        sums = np.zeros((ny, nx))
        counts = np.zeros((ny, nx), dtype=np.int64)
        np.add.at(sums, (iy - self.iy0, ix - self.ix0), pts[:, 2])
        np.add.at(counts, (iy - self.iy0, ix - self.ix0), 1)

        self.ok = counts > 0
        self.height = np.where(self.ok, sums / np.maximum(counts, 1), np.nan)

        # Central differences, only where both neighbours are observed.
        self.gx = np.zeros_like(self.height)
        self.gy = np.zeros_like(self.height)
        h = self.height
        ok = self.ok
        gx = np.zeros_like(h)
        gy = np.zeros_like(h)
        gx[:, 1:-1] = np.where(ok[:, :-2] & ok[:, 2:],
                               (h[:, 2:] - h[:, :-2]) / (2.0 * self.res), 0.0)
        gy[1:-1, :] = np.where(ok[:-2, :] & ok[2:, :],
                               (h[2:, :] - h[:-2, :]) / (2.0 * self.res), 0.0)
        self.gx, self.gy = gx, gy

    def __len__(self) -> int:
        return int(self.ok.sum())

    def surface(self) -> np.ndarray:
        """Occupied cells as (x, y, z) world points."""
        iy, ix = np.nonzero(self.ok)
        if iy.size == 0:
            return np.empty((0, 3))
        x = (ix + self.ix0) * self.res
        y = (iy + self.iy0) * self.res
        z = self.height[iy, ix]
        return np.stack([x, y, z], axis=1)

    def height_at(self, x, y):
        """Height and local gradient at (x, y); invalid cells return NaN / 0."""
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        ix = np.rint(x / self.res).astype(np.int64) - self.ix0
        iy = np.rint(y / self.res).astype(np.int64) - self.iy0
        inside = ((ix >= 0) & (ix < self.ok.shape[1])
                  & (iy >= 0) & (iy < self.ok.shape[0]))
        ix_c = np.clip(ix, 0, self.ok.shape[1] - 1)
        iy_c = np.clip(iy, 0, self.ok.shape[0] - 1)
        ok = inside & self.ok[iy_c, ix_c]
        h = np.where(ok, self.height[iy_c, ix_c], np.nan)
        gx = np.where(ok, self.gx[iy_c, ix_c], 0.0)
        gy = np.where(ok, self.gy[iy_c, ix_c], 0.0)
        return h, gx, gy, ok
