"""High-level inertia recomputation service."""

from __future__ import annotations

from typing import List, Optional

from urdf_mim.domain.robot import Robot, Link
from urdf_mim.domain.inertia import Inertial
from urdf_mim.geometry_engine.aggregator import compute_link_inertial


class InertiaCalculator:
    def __init__(self, mesh_dirs: Optional[List[str]] = None):
        self.mesh_dirs = mesh_dirs or []

    def recompute_link(
        self,
        link: Link,
        density: Optional[float] = None,
        mass: Optional[float] = None,
        fill_factor: float = 1.0,
    ) -> Inertial:
        geoms = link.geometries_for_inertia()
        inertial = compute_link_inertial(
            geoms,
            density=density,
            total_mass=mass,
            fill_factor=fill_factor,
            mesh_dirs=self.mesh_dirs,
        )
        link.inertial = inertial
        return inertial

    def recompute_robot(
        self,
        robot: Robot,
        density: Optional[float] = None,
        fill_factor: float = 1.0,
        only_links: Optional[List[str]] = None,
    ) -> None:
        for name, link in robot.links.items():
            if only_links and name not in only_links:
                continue
            # Prefer existing material assignment density if present
            dens = density
            fill = fill_factor
            if link.material_assignment is not None:
                dens = link.material_assignment.effective_density
                fill = 1.0  # already applied
            self.recompute_link(link, density=dens, fill_factor=fill)

    def set_mass(self, robot: Robot, link_name: str, mass: float) -> Inertial:
        if link_name not in robot.links:
            raise KeyError(f"Link '{link_name}' not found")
        return self.recompute_link(robot.links[link_name], mass=mass)

    def set_density(
        self,
        robot: Robot,
        link_name: str,
        density: float,
        fill_factor: float = 1.0,
    ) -> Inertial:
        if link_name not in robot.links:
            raise KeyError(f"Link '{link_name}' not found")
        return self.recompute_link(
            robot.links[link_name], density=density, fill_factor=fill_factor
        )
