"""Pure-function tests for the V1.5 source adapter's body->world transform."""
import math

import numpy as np

from a3d_nav.source_v15 import body_to_world


def test_identity_pose():
    pts = np.array([[1.0, 2.0, 3.0], [-0.5, 0.25, 0.0]])
    out = body_to_world(pts, np.array([0.0, 0.0, 0.0, 0.0]))
    np.testing.assert_allclose(out, pts)


def test_yaw_90_rotation():
    pts = np.array([[1.0, 0.0, 0.0]])
    out = body_to_world(pts, np.array([10.0, 20.0, 0.5, math.pi / 2.0]))
    # +x body -> +y world
    np.testing.assert_allclose(out, np.array([[10.0, 21.0, 0.5]]), atol=1e-9)


def test_translation_and_z():
    pts = np.array([[0.0, 0.0, 1.0]])
    out = body_to_world(pts, np.array([-3.0, 4.0, 0.2, 0.0]))
    np.testing.assert_allclose(out, np.array([[-3.0, 4.0, 1.2]]), atol=1e-9)


def test_empty():
    out = body_to_world(np.empty((0, 3)), np.zeros(4))
    assert out.shape == (0, 3)
