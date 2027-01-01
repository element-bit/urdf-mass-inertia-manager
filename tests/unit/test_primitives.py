"""Unit tests for analytic inertia formulas."""

import numpy as np
from urdf_mim.geometry_engine.primitives import box_inertia, cylinder_inertia, sphere_inertia


def test_box_inertia_symmetric():
    I = box_inertia(12.0, (1.0, 1.0, 1.0))
    # For a 1x1x1 cube of mass 12, Ixx = 12/12 * (1+1) = 2
    assert abs(I.ixx - 2.0) < 1e-9
    assert abs(I.iyy - 2.0) < 1e-9
    assert abs(I.izz - 2.0) < 1e-9
    assert I.is_positive_definite()


def test_sphere_inertia():
    I = sphere_inertia(5.0, 1.0)
    expected = 0.4 * 5.0 * 1.0
    assert abs(I.ixx - expected) < 1e-9
    assert I.is_positive_definite()


def test_cylinder_inertia():
    I = cylinder_inertia(2.0, 0.1, 0.5)
    assert I.ixx == I.iyy
    assert I.is_positive_definite()
