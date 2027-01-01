"""Aggregate multiple geometries into a single link inertial."""

from __future__ import annotations

from typing import List, Optional

import numpy as np

from urdf_mim.domain.geometry import Geometry, MeshGeometry
from urdf_mim.domain.inertia import Inertial, InertiaTensor, Pose
from urdf_mim.geometry_engine.mesh_processor import load_mesh


def _parallel_axis(I_com: InertiaTensor, mass: float, offset: np.ndarray) -> InertiaTensor:
    """Shift inertia tensor from CoM to a new point using parallel-axis theorem."""
    x, y, z = offset
    d2 = x * x + y * y + z * z
    # I_new = I_com + m * (d²·1 - r·rᵀ)
    extra = mass * np.array([
        [y * y + z * z, -x * y, -x * z],
        [-x * y, x * x + z * z, -y * z],
        [-x * z, -y * z, x * x + y * y],
    ])
    return InertiaTensor.from_matrix(I_com.as_matrix() + extra)


def compute_link_inertial(
    geometries: List[Geometry],
    density: Optional[float] = None,
    total_mass: Optional[float] = None,
    fill_factor: float = 1.0,
    mesh_dirs: Optional[list[str]] = None,
) -> Inertial:
    """
    Compute a single Inertial for a list of geometries.

    Priority:
      1. If total_mass is given → distribute mass proportional to volume
      2. Else if density is given → mass = density * volume * fill_factor
      3. Else fall back to a tiny default mass
    """
    if not geometries:
        # Default tiny inertial to keep simulation happy
        return Inertial(
            mass=0.001,
            origin=Pose(),
            inertia=InertiaTensor(1e-6, 0, 0, 1e-6, 0, 1e-6),
        )

    # Ensure meshes are loaded
    for g in geometries:
        if isinstance(g, MeshGeometry) and g._mesh is None and g.filename:
            g._mesh = load_mesh(g.filename, g.scale, mesh_dirs)

    volumes = []
    local_coms = []
    for g in geometries:
        vol = max(g.volume(), 1e-12)
        volumes.append(vol)
        # CoM in link frame = geometry origin + rotated local CoM
        R = g.origin.rotation_matrix()
        local_com = g.local_com()
        com_link = g.origin.as_xyz_array() + R @ local_com
        local_coms.append(com_link)

    volumes = np.asarray(volumes)
    total_vol = float(np.sum(volumes))

    if total_mass is not None and total_mass > 0:
        masses = total_mass * (volumes / total_vol)
    elif density is not None and density > 0:
        masses = density * fill_factor * volumes
    else:
        # very small default
        masses = np.full_like(volumes, 0.001 / len(volumes))

    total_m = float(np.sum(masses))
    if total_m <= 0:
        total_m = 0.001
        masses = np.full_like(volumes, total_m / len(volumes))

    # Weighted CoM
    com = np.zeros(3)
    for m, c in zip(masses, local_coms):
        com += m * c
    com /= total_m

    # Aggregate inertia at the common CoM
    I_total = InertiaTensor(0, 0, 0, 0, 0, 0)
    for g, m, c in zip(geometries, masses, local_coms):
        # Local inertia at geometry CoM, then rotate into link frame
        I_local = g.local_inertia(m)
        R = g.origin.rotation_matrix()
        I_link = I_local.rotate(R)
        # Parallel axis shift from geometry CoM to overall CoM
        offset = c - com
        I_shifted = _parallel_axis(I_link, m, offset)
        I_total = I_total + I_shifted

    # Guard against numerical issues
    if not I_total.is_positive_definite():
        # Add a tiny diagonal
        I_total = InertiaTensor(
            ixx=max(I_total.ixx, 1e-8),
            ixy=I_total.ixy,
            ixz=I_total.ixz,
            iyy=max(I_total.iyy, 1e-8),
            iyz=I_total.iyz,
            izz=max(I_total.izz, 1e-8),
        )

    return Inertial(
        mass=total_m,
        origin=Pose(xyz=tuple(com), rpy=(0.0, 0.0, 0.0)),
        inertia=I_total,
    )
