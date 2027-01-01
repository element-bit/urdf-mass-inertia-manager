"""Analytic inertia formulas for primitive shapes."""

from urdf_mim.domain.inertia import InertiaTensor


def box_inertia(mass: float, size) -> InertiaTensor:
    x, y, z = size
    return InertiaTensor(
        ixx=mass / 12.0 * (y * y + z * z),
        iyy=mass / 12.0 * (x * x + z * z),
        izz=mass / 12.0 * (x * x + y * y),
        ixy=0.0, ixz=0.0, iyz=0.0,
    )


def cylinder_inertia(mass: float, radius: float, length: float) -> InertiaTensor:
    """Cylinder aligned with Z axis."""
    ixx = iyy = mass / 12.0 * (3 * radius * radius + length * length)
    izz = 0.5 * mass * radius * radius
    return InertiaTensor(ixx=ixx, ixy=0.0, ixz=0.0, iyy=iyy, iyz=0.0, izz=izz)


def sphere_inertia(mass: float, radius: float) -> InertiaTensor:
    i = 0.4 * mass * radius * radius
    return InertiaTensor(ixx=i, ixy=0.0, ixz=0.0, iyy=i, iyz=0.0, izz=i)
