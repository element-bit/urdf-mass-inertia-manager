"""Mesh loading and property extraction using trimesh."""

from __future__ import annotations

from pathlib import Path
from typing import Optional, Tuple, List
import os
import re

import numpy as np

try:
    import trimesh
except ImportError:
    trimesh = None


def _strip_package_uri(filename: str) -> str:
    """Convert package://PkgName/path/to/file.STL → path/to/file.STL or just the basename."""
    if filename.startswith("package://"):
        # package://PackageName/meshes/foo.STL  →  meshes/foo.STL
        rest = filename[len("package://"):]
        # drop the package name segment
        parts = rest.split("/", 1)
        if len(parts) == 2:
            return parts[1]
        return rest
    if filename.startswith("file://"):
        return filename[len("file://"):]
    return filename


def _candidate_paths(filename: str, mesh_dirs: Optional[List[str]]) -> List[Path]:
    """Generate possible filesystem locations for a mesh reference."""
    cleaned = _strip_package_uri(filename)
    name = Path(cleaned).name
    candidates: List[Path] = []

    # 1. As-is absolute / relative
    candidates.append(Path(filename))
    candidates.append(Path(cleaned))

    # 2. Just the basename
    candidates.append(Path(name))

    # 3. Inside every provided mesh directory
    if mesh_dirs:
        for d in mesh_dirs:
            base = Path(d)
            candidates.append(base / name)
            candidates.append(base / cleaned)
            # also try common subfolders
            candidates.append(base / "meshes" / name)
            candidates.append(base / "mesh" / name)

    # 4. Environment ROS package path hints (best-effort)
    ros_pkg = os.environ.get("ROS_PACKAGE_PATH", "")
    if ros_pkg and filename.startswith("package://"):
        pkg_name = filename[len("package://"):].split("/", 1)[0]
        for root in ros_pkg.split(os.pathsep):
            candidates.append(Path(root) / pkg_name / "meshes" / name)
            candidates.append(Path(root) / pkg_name / cleaned)

    return candidates


def load_mesh(
    filename: str,
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0),
    mesh_dirs: Optional[list[str]] = None,
) -> Optional["trimesh.Trimesh"]:
    """Load a mesh file, applying scale. Returns None on failure."""
    if trimesh is None or not filename:
        return None

    path = None
    for candidate in _candidate_paths(filename, mesh_dirs):
        if candidate.is_file():
            path = candidate
            break

    if path is None:
        return None

    try:
        mesh = trimesh.load(str(path), force="mesh")
        if isinstance(mesh, trimesh.Scene):
            geoms = list(mesh.geometry.values())
            if not geoms:
                return None
            mesh = geoms[0]

        if not isinstance(mesh, trimesh.Trimesh):
            return None

        scale_arr = np.asarray(scale, dtype=float)
        if not np.allclose(scale_arr, 1.0):
            mesh.apply_scale(scale_arr)

        if not mesh.is_watertight:
            try:
                mesh.fill_holes()
            except Exception:
                pass

        return mesh
    except Exception:
        return None


def compute_mesh_properties(mesh: "trimesh.Trimesh") -> dict:
    """Return volume, center_mass, moment_inertia for a trimesh."""
    if mesh is None:
        return {"volume": 0.0, "center_mass": np.zeros(3), "moment_inertia": np.eye(3)}

    vol = float(mesh.volume) if mesh.volume else 0.0
    com = np.asarray(mesh.center_mass, dtype=float)
    inertia = np.asarray(mesh.moment_inertia, dtype=float)
    return {
        "volume": vol,
        "center_mass": com,
        "moment_inertia": inertia,
    }
