"""M2: a single-valued 2.5D ground surface extracted from FAST-LIO's 15 m map.

The navigation stack keeps two maps:

* **M1** -- FAST-LIO2's 15 m, 0.2 m-voxel 3D point cloud (``/lio/local_map``).
  It is the map that the iEKF is built on; A3D never edits it.
* **M2** -- this module.  A 2.5D height field of the *ground* inside the same
  15 m sphere, rebuilt from M1.  A3D/A3D-E consume M2 only.

Why a separate M2?
------------------
A3D's terrain module fits a plane to every 1 m x 0.57 m SS-Map cell and asks
for pitch/roll.  M1 is a 3D map: a cell on a wall/step contains a vertical
point column, a cell under a roof contains both ground and roof returns, and a
sparse cell may contain a single stray point 0.2-0.3 m above the surface.  The
SVD plane fit is not robust to those (one outlier is enough to invent a 20 deg
roll), which is exactly what killed V2.1 in the concave run.

M2 is deliberately the representation A3D was designed for:

* one z per (x, y) cell -- no multi-layer columns;
* vertical faces, overhangs and floating fragments do not enter the field;
* the surface may undulate, but it is *coherent*: small disconnected
  fragments are removed, while genuine terrain (including the top of a step)
  is kept so the height jump between adjacent cells still tells A3D that the
  step is not traversable;
* a 3x3 despike pass removes isolated cells whose z disagrees with all eight
  neighbours (the "one stray point invents a roll" failure).

No ROS dependencies; pure NumPy so it is unit-testable and reusable.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np


@dataclass
class SurfaceParams:
    """Tunables for the M1 -> M2 conversion."""

    # --- raster ---------------------------------------------------------
    resolution: float = 0.20        # [m] M2 cell size
    radius: float = 15.0            # [m] keep the same sphere as M1
    # Points further than these from the robot are not terrain we can reach
    # in the local planning horizon; dropping them keeps the grid small.
    max_height_above_robot: float = 3.0   # [m]
    max_depth_below_robot: float = 3.0    # [m]

    # --- ground surface -------------------------------------------------
    # A cell keeps its *lowest* return: the roof/overhang above a visible
    # ground point never becomes the ground height of that cell.
    min_cell_points: int = 1
    # Isolated cells whose height disagrees with the 3x3 neighbourhood are
    # replaced by the neighbourhood median (despike).  std guard: a real
    # step has a high neighbourhood std and is left untouched.
    despike_threshold: float = 0.20  # [m]
    despike_std: float = 0.12        # [m]
    despike_passes: int = 1
    # A cell with no finite 8-neighbour is removed (floating speckle).
    min_neighbours: int = 1
    # 3x3 median smoothing.  A median (not a mean) preserves slopes and
    # keeps a step as a step, while removing the small-scale z roughness of
    # the voxel map that otherwise tilts A3D's 1 m plane fit.  This is the
    # single most effective knob on the concave failure snapshot.
    smooth_passes: int = 2
    smooth_min_neighbours: int = 7   # only fill a hole surrounded on 7/8 sides


    # --- connectivity ---------------------------------------------------
    # Connectivity is about *fragmentation*, not steepness: A3D's own
    # pitch/roll gate decides whether a steep cell is traversable, so a
    # continuous 45 deg hillside must stay in one patch.  Set a finite slope
    # only for experiments that want to pre-cut very steep terrain.
    connect_slope_deg: float = 90.0
    # Components smaller than this are fragmented noise / floating patches.
    # The component that contains the robot is always kept.
    min_component_cells: int = 15
    # False: keep only the robot's component (strict "coherent ground").
    # True : also keep other large components, so the top of a step/terrace
    #        survives as a height jump instead of disappearing.  This is the
    #        current default: the jump is what lets A3D reject the step.
    keep_disconnected_components: bool = True

    # --- diagnostics ----------------------------------------------------
    wall_extent: float = 0.50       # [m] z-span counted as a wall/step cell

    def cell_index(self, x: np.ndarray, y: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return (np.floor(np.asarray(x) / self.resolution).astype(np.int64),
                np.floor(np.asarray(y) / self.resolution).astype(np.int64))


@dataclass
class SurfaceResult:
    points: np.ndarray                       # (K,3) world-frame cell centres
    grid: np.ndarray                         # (ny,nx) height field, NaN = no data
    x0: int = 0                              # cell origin (world = (i+x0+0.5)*res)
    y0: int = 0
    stats: dict = field(default_factory=dict)

    def __len__(self) -> int:
        return int(self.points.shape[0])


# --------------------------------------------------------------------------- #
# Rasterisation
# --------------------------------------------------------------------------- #
def _rasterise(pts: np.ndarray, p: SurfaceParams):
    """Per-cell min/max z and count; returns a NaN-filled (ny,nx) grid."""
    ix, iy = p.cell_index(pts[:, 0], pts[:, 1])
    x0, y0 = int(ix.min()), int(iy.min())
    nx = int(ix.max()) - x0 + 1
    ny = int(iy.max()) - y0 + 1
    key = (ix - x0) * ny + (iy - y0)

    order = np.argsort(key, kind='stable')
    key_s = key[order]
    z_s = pts[order, 2]
    uniq, start = np.unique(key_s, return_index=True)
    ends = np.r_[start[1:], len(z_s)]
    cnt = ends - start
    zmin = np.minimum.reduceat(z_s, start)
    zmax = np.maximum.reduceat(z_s, start)

    gy = (uniq % ny).astype(np.int64)
    gx = (uniq // ny).astype(np.int64)
    grid = np.full((ny, nx), np.nan)
    grid[gy, gx] = zmin            # lowest return == ground candidate
    counts = np.zeros((ny, nx), dtype=np.int32)
    counts[gy, gx] = cnt
    extent = np.zeros((ny, nx))
    extent[gy, gx] = zmax - zmin
    return grid, counts, extent, x0, y0


# --------------------------------------------------------------------------- #
# Despike / speckle removal
# --------------------------------------------------------------------------- #
def _neighbour_stack(grid: np.ndarray) -> np.ndarray:
    ny, nx = grid.shape
    pad = np.pad(grid, 1, constant_values=np.nan)
    return np.stack([
        pad[1 + dy:1 + dy + ny, 1 + dx:1 + dx + nx]
        for dy in (-1, 0, 1) for dx in (-1, 0, 1)
    ])


def _nanmedian9(stack: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Median over axis 0 of a (9,ny,nx) stack, ignoring NaNs.

    np.nanmedian builds masked arrays and is ~30x slower; sorting 9 values
    and taking the lower middle is exact enough for a 3x3 filter.
    """
    valid = np.isfinite(stack)
    cnt = valid.sum(axis=0)
    ordered = np.sort(stack, axis=0)          # NaNs sort to the end
    idx = np.clip(cnt // 2, 0, stack.shape[0] - 1)
    med = np.take_along_axis(ordered, idx[None], axis=0)[0]
    med = np.where(cnt > 0, med, np.nan)
    return med, cnt


def _nanstd9(stack: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    valid = np.isfinite(stack)
    cnt = valid.sum(axis=0)
    x = np.where(valid, stack, 0.0)
    n = np.maximum(cnt, 1)
    mean = x.sum(axis=0) / n
    var = (x * x).sum(axis=0) / n - mean * mean
    return np.sqrt(np.maximum(var, 0.0)), cnt


def _despike(grid: np.ndarray, p: SurfaceParams) -> tuple[np.ndarray, int, int]:
    """Replace isolated spikes by the neighbourhood median, drop specks.

    Returns (grid, n_spikes, n_isolated).
    """
    out = grid.copy()
    n_spikes = 0
    n_isolated = 0
    for _ in range(max(0, p.despike_passes)):
        stack = _neighbour_stack(out)
        med, _cnt = _nanmedian9(stack)
        std, _ = _nanstd9(stack)
        finite = np.isfinite(out)
        bad = (finite & np.isfinite(med)
               & (np.abs(out - med) > p.despike_threshold)
               & (std < p.despike_std))
        out[bad] = med[bad]
        n_spikes += int(bad.sum())

        stack = _neighbour_stack(out)
        nbr = np.sum(np.isfinite(stack), axis=0) - 1
        speck = np.isfinite(out) & (nbr < p.min_neighbours)
        out[speck] = np.nan
        n_isolated += int(speck.sum())
    return out, n_spikes, n_isolated


# --------------------------------------------------------------------------- #
# Connectivity
# --------------------------------------------------------------------------- #
def _median_smooth(grid: np.ndarray, p: SurfaceParams) -> tuple[np.ndarray, int]:
    """3x3 median filter; fill only near-fully-surrounded holes."""
    out = grid.copy()
    filled = 0
    for _ in range(max(0, p.smooth_passes)):
        stack = _neighbour_stack(out)
        med, n = _nanmedian9(stack)
        finite = np.isfinite(out)
        fill = (~finite) & (n >= p.smooth_min_neighbours)
        out = np.where(finite, med, np.where(fill, med, np.nan))
        filled += int(fill.sum())
    return out, filled


def _label_runs(grid: np.ndarray):
    """Fast 8-connected labelling for the default fragmentation-only mode.

    Row runs instead of per-cell unions: a 15 m disc has ~100-200 runs, so
    the union-find sees hundreds of elements, not 10k cells.
    """
    ny, nx = grid.shape
    finite = np.isfinite(grid)
    labels = np.full((ny, nx), -1, dtype=np.int32)
    parent: list[int] = []
    rank: list[int] = []

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra == rb:
            return
        if rank[ra] < rank[rb]:
            ra, rb = rb, ra
        parent[rb] = ra
        if rank[ra] == rank[rb]:
            rank[ra] += 1

    prev: list[tuple[int, int, int]] = []
    n_runs = 0
    for y in range(ny):
        row = finite[y]
        if not row.any():
            prev = []
            continue
        edges = np.diff(np.r_[False, row, False].astype(np.int8))
        starts = np.nonzero(edges == 1)[0].tolist()
        ends = (np.nonzero(edges == -1)[0] - 1).tolist()
        cur: list[tuple[int, int, int]] = []
        for sx, ex in zip(starts, ends):
            lab = n_runs
            n_runs += 1
            parent.append(lab)
            rank.append(0)
            labels[y, sx:ex + 1] = lab
            cur.append((sx, ex, lab))
        for sx, ex, lab in cur:
            for psx, pex, plab in prev:
                if psx <= ex + 1 and pex >= sx - 1:   # 8-connectivity
                    union(lab, plab)
        prev = cur

    if n_runs == 0:
        return labels, 0
    roots = np.fromiter((find(i) for i in range(n_runs)), dtype=np.int64,
                        count=n_runs)
    uniq, inv = np.unique(roots, return_inverse=True)
    lut = inv.astype(np.int32)
    out = np.full_like(labels, -1)
    m = labels >= 0
    out[m] = lut[labels[m]]
    return out, int(uniq.size)


def _label_components(grid: np.ndarray, p: SurfaceParams):
    """8-connected components, optionally limited by a cell-to-cell step.

    The default fragmentation-only mode (90 deg) uses the fast row-run path;
    a finite slope keeps the per-cell union-find for the step test.
    """
    if p.connect_slope_deg >= 89.0:
        return _label_runs(grid)

    ny, nx = grid.shape
    finite = np.isfinite(grid)
    ys, xs = np.nonzero(finite)
    n = int(ys.size)
    if n == 0:
        return np.full((ny, nx), -1, dtype=np.int32), 0

    idx = np.full((ny, nx), -1, dtype=np.int64)
    idx[ys, xs] = np.arange(n, dtype=np.int64)
    parent = np.arange(n, dtype=np.int64)
    rank = np.zeros(n, dtype=np.int8)

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = int(parent[a])
        return a

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra == rb:
            return
        if rank[ra] < rank[rb]:
            ra, rb = rb, ra
        parent[rb] = ra
        if rank[ra] == rank[rb]:
            rank[ra] += 1

    max_step = math.tan(math.radians(max(1.0, p.connect_slope_deg))) * p.resolution
    for dy, dx in ((0, 1), (1, -1), (1, 0), (1, 1)):
        yy = ys + dy
        xx = xs + dx
        inside = (yy >= 0) & (yy < ny) & (xx >= 0) & (xx < nx)
        if not np.any(inside):
            continue
        jj = idx[yy[inside], xx[inside]]
        ii = np.nonzero(inside)[0]
        good = jj >= 0
        ii = ii[good]
        jj = jj[good]
        if ii.size == 0:
            continue
        z1 = grid[ys[ii], xs[ii]]
        z2 = grid[yy[ii], xx[ii]]
        ok = np.abs(z1 - z2) <= max_step * math.hypot(dx, dy) + 1e-9
        ii, jj = ii[ok], jj[ok]
        for a, b in zip(ii.tolist(), jj.tolist()):
            union(a, b)

    roots = np.fromiter((find(i) for i in range(n)), dtype=np.int64, count=n)
    uniq, inv = np.unique(roots, return_inverse=True)
    labels = np.full((ny, nx), -1, dtype=np.int32)
    labels[ys, xs] = inv.astype(np.int32)
    return labels, int(uniq.size)


def _keep_mask(labels: np.ndarray, n_labels: int, grid: np.ndarray,
               robot_xy, p: SurfaceParams, x0: int, y0: int) -> tuple[np.ndarray, dict]:
    """Keep large components (plus the robot's component)."""
    finite = np.isfinite(grid)
    sizes = np.bincount(labels[finite].ravel(), minlength=n_labels) if finite.any() \
        else np.zeros(0, dtype=int)
    keep = np.zeros(n_labels, dtype=bool)
    for k in range(n_labels):
        if sizes[k] >= p.min_component_cells:
            keep[k] = True
    # Never drop the patch the robot is standing on, even when it is small
    # (sparse startup map).
    seed_label = -1
    if finite.any() and robot_xy is not None:
        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        iy, ix = np.nonzero(finite)
        if iy.size:
            wx = (ix + x0 + 0.5) * p.resolution
            wy = (iy + y0 + 0.5) * p.resolution
            j = int(np.argmin((wx - rx) ** 2 + (wy - ry) ** 2))
            seed_label = int(labels[iy[j], ix[j]])
    if seed_label >= 0:
        keep[seed_label] = True

    mask = np.zeros_like(grid, dtype=bool)
    if finite.any():
        valid = labels >= 0
        lut = np.zeros(max(n_labels, 1), dtype=bool)
        lut[:len(keep)] = keep
        mask[valid] = lut[labels[valid]]

    if not p.keep_disconnected_components:
        mask = np.zeros_like(mask)
        if seed_label >= 0:
            mask = labels == seed_label
    info = {
        'components': int(n_labels),
        'kept_components': int(keep.sum()),
        'largest_component_cells': int(sizes.max()) if sizes.size else 0,
        'seed_component': int(seed_label),
    }
    return mask, info


# --------------------------------------------------------------------------- #
# Public API
# --------------------------------------------------------------------------- #
def build_surface(points: np.ndarray, robot_xy, params: SurfaceParams | None = None,
                  robot_z: float | None = None) -> SurfaceResult:
    """Convert M1 (world-frame 3D points) into M2 (world-frame 2.5D ground).

    ``robot_xy`` is the robot position in the same frame as ``points``; it is
    used to protect the component under the robot and to crop the sphere.
    """
    p = params or SurfaceParams()
    t0 = time.perf_counter()
    pts = np.asarray(points, dtype=float)
    if pts.size == 0:
        return SurfaceResult(np.empty((0, 3)), np.zeros((1, 1)), 0, 0,
                             {'n_in': 0, 'n_out': 0})
    pts = pts[np.isfinite(pts).all(axis=1)]
    if pts.shape[0] == 0:
        return SurfaceResult(np.empty((0, 3)), np.zeros((1, 1)), 0, 0,
                             {'n_in': 0, 'n_out': 0})

    n_in = int(pts.shape[0])
    rx, ry = (float(robot_xy[0]), float(robot_xy[1])) if robot_xy is not None else (0.0, 0.0)
    rr = np.hypot(pts[:, 0] - rx, pts[:, 1] - ry)
    inside = rr <= p.radius
    if robot_z is not None:
        dz = pts[:, 2] - float(robot_z)
        inside &= (dz >= -p.max_depth_below_robot) & (dz <= p.max_height_above_robot)
    pts = pts[inside]
    if pts.shape[0] < 4:
        return SurfaceResult(np.empty((0, 3)), np.zeros((1, 1)), 0, 0,
                             {'n_in': n_in, 'n_out': 0})

    grid, counts, extent, x0, y0 = _rasterise(pts, p)
    if p.min_cell_points > 1:
        grid[counts < p.min_cell_points] = np.nan
    grid, n_spikes, n_isolated = _despike(grid, p)
    grid, n_filled = _median_smooth(grid, p)
    labels, n_labels = _label_components(grid, p)
    mask, comp_info = _keep_mask(labels, n_labels, grid, (rx, ry), p, x0, y0)

    iy, ix = np.nonzero(mask & np.isfinite(grid))
    z = grid[iy, ix]
    x = (ix + x0 + 0.5) * p.resolution
    y = (iy + y0 + 0.5) * p.resolution
    out = np.stack([x, y, z], axis=1)

    wall_cells = int(np.sum(mask & (extent > p.wall_extent)))
    stats = {
        'n_in': n_in,
        'n_cropped': int(n_in - pts.shape[0]),
        'n_cells': int(np.isfinite(grid).sum()),
        'n_out': int(out.shape[0]),
        'n_spikes': int(n_spikes),
        'n_isolated': int(n_isolated),
        'n_filled': int(n_filled),
        'wall_cells': wall_cells,
        'build_ms': (time.perf_counter() - t0) * 1e3,
        'resolution': p.resolution,
        **comp_info,
    }
    return SurfaceResult(out, grid, x0, y0, stats)
