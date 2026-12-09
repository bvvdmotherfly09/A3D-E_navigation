"""Unit tests for the M1 -> M2 2.5D surface builder (no ROS)."""
import math

import numpy as np

from a3d_nav.surface_map import SurfaceParams, build_surface


def _grid(xmin=-10.0, xmax=10.0, ymin=-10.0, ymax=10.0, step=0.2, z=0.0):
    xs = np.arange(xmin, xmax + 1e-9, step)
    ys = np.arange(ymin, ymax + 1e-9, step)
    X, Y = np.meshgrid(xs, ys, indexing='xy')
    return np.stack([X.ravel(), Y.ravel(), np.full(X.size, z)], axis=1)


def test_flat_surface_is_kept():
    pts = _grid()
    res = build_surface(pts, (0.0, 0.0))
    assert len(res) > 9000
    assert abs(res.points[:, 2].mean()) < 1e-6
    assert res.stats['components'] == 1


def test_moderate_slope_is_traversable():
    pts = _grid()
    pts[:, 2] = pts[:, 0] * math.tan(math.radians(20.0))
    res = build_surface(pts, (0.0, 0.0))
    assert len(res) > 9000
    # the surface follows the slope, it is not flattened
    z_range = res.points[:, 2].max() - res.points[:, 2].min()
    assert z_range > 7.0


def test_steep_slope_stays_coherent():
    pts = _grid()
    pts[:, 2] = pts[:, 0] * math.tan(math.radians(45.0))
    res = build_surface(pts, (0.0, 0.0))
    # M2 must not pre-cut steep terrain: A3D's pitch/roll gate owns that
    # decision.  A continuous 45 deg slope is one coherent patch.
    assert len(res) > 9000
    assert res.stats['components'] == 1


def test_step_is_kept_as_height_jump():
    pts = _grid()
    pts[:, 2] = (pts[:, 0] > 0.0).astype(float)
    res = build_surface(pts, (0.0, 0.0))
    # Both levels are present in one patch, so A3D sees the jump; it is the
    # 1 m cell spanning the step that becomes non-traversable.
    assert res.stats['components'] == 1
    assert res.points[:, 2].min() == 0.0
    assert res.points[:, 2].max() == 1.0


def test_roof_above_visible_ground_is_ignored():
    ground = _grid()
    # add a 1 m x 1 m roof at z=2, with ground points still below it
    xs = np.arange(1.0, 2.0 + 1e-9, 0.2)
    ys = np.arange(1.0, 2.0 + 1e-9, 0.2)
    X, Y = np.meshgrid(xs, ys, indexing='xy')
    roof = np.stack([X.ravel(), Y.ravel(), np.full(X.size, 2.0)], axis=1)
    res = build_surface(np.vstack([ground, roof]), (0.0, 0.0))
    # the cell keeps the lowest return, so no high surface appears
    assert res.points[:, 2].max() < 0.1


def test_outlier_spike_is_despiked():
    pts = _grid()
    # one cell loses its ground point and gains a 1 m ghost
    keep = ~((np.abs(pts[:, 0] - 2.0) < 0.01) & (np.abs(pts[:, 1] - 2.0) < 0.01))
    pts = pts[keep]
    pts = np.vstack([pts, [[2.0, 2.0, 1.0]]])
    res = build_surface(pts, (0.0, 0.0))
    assert res.points[:, 2].max() < 0.1


def test_empty_input():
    res = build_surface(np.empty((0, 3)), (0.0, 0.0))
    assert len(res) == 0


def test_radius_crop():
    pts = _grid(xmin=-20.0, xmax=20.0, ymin=-20.0, ymax=20.0)
    res = build_surface(pts, (0.0, 0.0))
    r = np.hypot(res.points[:, 0], res.points[:, 1])
    assert r.max() <= 15.0 + 0.2
