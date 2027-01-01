"""Geometry hierarchy used for volume / CoM / inertia computation."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np

from .inertia import Pose, InertiaTensor


class Geometry(ABC):
    """Abstract base for all geometric shapes."""

    origin: Pose = field(default_factory=Pose)
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0)

    @abstractmethod
    def volume(self) -> float:
        """Return volume in m³ (after scale)."""

    @abstractmethod
    def local_com(self) -> np.ndarray:
        """Center of mass in the geometry's local frame."""

    @abstractmethod
    def local_inertia(self, mass: float) -> InertiaTensor:
        """Inertia tensor at local CoM, aligned with local axes."""


@dataclass
class Box(Geometry):
    size: Tuple[float, float, float] = (0.1, 0.1, 0.1)  # x, y, z
    origin: Pose = field(default_factory=Pose)
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0)

    def _scaled_size(self) -> np.ndarray:
        return np.asarray(self.size) * np.asarray(self.scale)

    def volume(self) -> float:
        s = self._scaled_size()
        return float(np.prod(s))

    def local_com(self) -> np.ndarray:
        return np.zeros(3)

    def local_inertia(self, mass: float) -> InertiaTensor:
        x, y, z = self._scaled_size()
        return InertiaTensor(
            ixx=mass / 12.0 * (y * y + z * z),
            iyy=mass / 12.0 * (x * x + z * z),
            izz=mass / 12.0 * (x * x + y * y),
            ixy=0.0, ixz=0.0, iyz=0.0,
        )


@dataclass
class Cylinder(Geometry):
    radius: float = 0.05
    length: float = 0.1
    origin: Pose = field(default_factory=Pose)
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0)

    def volume(self) -> float:
        # scale is applied as (radial, radial, axial) approximately
        r = self.radius * (self.scale[0] + self.scale[1]) / 2.0
        h = self.length * self.scale[2]
        return float(np.pi * r * r * h)

    def local_com(self) -> np.ndarray:
        return np.zeros(3)

    def local_inertia(self, mass: float) -> InertiaTensor:
        r = self.radius * (self.scale[0] + self.scale[1]) / 2.0
        h = self.length * self.scale[2]
        ixx = iyy = mass / 12.0 * (3 * r * r + h * h)
        izz = 0.5 * mass * r * r
        return InertiaTensor(ixx=ixx, ixy=0.0, ixz=0.0, iyy=iyy, iyz=0.0, izz=izz)


@dataclass
class Sphere(Geometry):
    radius: float = 0.05
    origin: Pose = field(default_factory=Pose)
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0)

    def volume(self) -> float:
        r = self.radius * np.mean(self.scale)
        return float(4.0 / 3.0 * np.pi * r ** 3)

    def local_com(self) -> np.ndarray:
        return np.zeros(3)

    def local_inertia(self, mass: float) -> InertiaTensor:
        r = self.radius * np.mean(self.scale)
        i = 0.4 * mass * r * r
        return InertiaTensor(ixx=i, ixy=0.0, ixz=0.0, iyy=i, iyz=0.0, izz=i)


@dataclass
class MeshGeometry(Geometry):
    filename: str = ""
    origin: Pose = field(default_factory=Pose)
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0)
    # Cached trimesh object (set by mesh processor)
    _mesh: Optional[object] = field(default=None, repr=False, compare=False)

    def volume(self) -> float:
        if self._mesh is None:
            return 0.0
        # trimesh already applies scale if we scaled the mesh
        return float(self._solid().volume)

    def is_approximate(self) -> bool:
        """True if the mesh is open or inside out, so its hull is used instead."""
        return self._mesh is not None and not self._mesh.is_volume

    def _solid(self):
        return self._mesh.convex_hull if self.is_approximate() else self._mesh

    def local_com(self) -> np.ndarray:
        if self._mesh is None:
            return np.zeros(3)
        return np.asarray(self._solid().center_mass, dtype=float)

    def local_inertia(self, mass: float) -> InertiaTensor:
        if self._mesh is None or self._solid().volume <= 0:
            # Fallback: treat as very small sphere
            return Sphere(radius=0.01).local_inertia(mass)
        # trimesh.moment_inertia is at CoM for the current mesh density=1
        # We scale it by the desired mass / volume
        I = np.asarray(self._solid().moment_inertia, dtype=float)
        vol = float(self._solid().volume)
        if vol > 0:
            I = I * (mass / vol)
        return InertiaTensor.from_matrix(I)
