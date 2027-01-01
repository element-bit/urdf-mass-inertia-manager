"""Inertia tensor and related geometric primitives."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

import numpy as np


@dataclass(frozen=True)
class Pose:
    """Position + orientation (RPY) relative to a parent frame."""

    xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self):
        # Store plain floats, so NumPy types never show up in text output
        object.__setattr__(self, "xyz", tuple(float(v) for v in self.xyz))
        object.__setattr__(self, "rpy", tuple(float(v) for v in self.rpy))

    def as_xyz_array(self) -> np.ndarray:
        return np.asarray(self.xyz, dtype=float)

    def rotation_matrix(self) -> np.ndarray:
        """Return 3x3 rotation matrix from RPY (roll, pitch, yaw)."""
        roll, pitch, yaw = self.rpy
        cr, sr = np.cos(roll), np.sin(roll)
        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)

        # ZYX convention (common in robotics)
        R = np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp,     cp * sr,                cp * cr],
        ])
        return R


@dataclass(frozen=True)
class InertiaTensor:
    """Symmetric 3x3 inertia tensor stored in the classic 6-component form."""

    ixx: float
    ixy: float
    ixz: float
    iyy: float
    iyz: float
    izz: float

    def as_matrix(self) -> np.ndarray:
        return np.array([
            [self.ixx, self.ixy, self.ixz],
            [self.ixy, self.iyy, self.iyz],
            [self.ixz, self.iyz, self.izz],
        ], dtype=float)

    @classmethod
    def from_matrix(cls, M: np.ndarray) -> "InertiaTensor":
        M = np.asarray(M, dtype=float)
        return cls(
            ixx=float(M[0, 0]),
            ixy=float(M[0, 1]),
            ixz=float(M[0, 2]),
            iyy=float(M[1, 1]),
            iyz=float(M[1, 2]),
            izz=float(M[2, 2]),
        )

    def is_positive_definite(self) -> bool:
        return bool(np.all(np.linalg.eigvalsh(self.as_matrix()) > 0))

    def is_physical(self, rel_tol: float = 1e-3) -> bool:
        """A real body has positive moments, each no larger than the other two combined."""
        a, b, c = np.linalg.eigvalsh(self.as_matrix())
        return bool(a > 0 and c <= (a + b) * (1 + rel_tol))

    def principal_moments(self) -> np.ndarray:
        return np.linalg.eigvalsh(self.as_matrix())

    def rotate(self, R: np.ndarray) -> "InertiaTensor":
        """Rotate tensor by rotation matrix R (new = R @ I @ R.T)."""
        I = self.as_matrix()
        I_new = R @ I @ R.T
        return InertiaTensor.from_matrix(I_new)

    def scale(self, factor: float) -> "InertiaTensor":
        return InertiaTensor(
            ixx=self.ixx * factor,
            ixy=self.ixy * factor,
            ixz=self.ixz * factor,
            iyy=self.iyy * factor,
            iyz=self.iyz * factor,
            izz=self.izz * factor,
        )

    def __add__(self, other: "InertiaTensor") -> "InertiaTensor":
        return InertiaTensor(
            ixx=self.ixx + other.ixx,
            ixy=self.ixy + other.ixy,
            ixz=self.ixz + other.ixz,
            iyy=self.iyy + other.iyy,
            iyz=self.iyz + other.iyz,
            izz=self.izz + other.izz,
        )


@dataclass
class Inertial:
    """Complete inertial properties of a link."""

    mass: float
    origin: Pose  # CoM relative to link frame
    inertia: InertiaTensor  # expressed at the origin, in link axes

    def is_valid(self) -> bool:
        return self.mass > 0.0 and self.inertia.is_positive_definite()
