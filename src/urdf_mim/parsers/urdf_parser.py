"""URDF loading using yourdfpy with fallback geometry extraction."""

from __future__ import annotations

from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

try:
    import yourdfpy
except ImportError:
    yourdfpy = None

from urdf_mim.domain.geometry import Box, Cylinder, Sphere, MeshGeometry, Geometry
from urdf_mim.domain.inertia import Inertial, InertiaTensor, Pose
from urdf_mim.domain.robot import Link, Joint, Robot


def _pose_from_origin(origin) -> Pose:
    if origin is None:
        return Pose()
    if isinstance(origin, np.ndarray):
        # yourdfpy gives origins as 4x4 transforms
        R = origin[:3, :3]
        pitch = float(np.arctan2(-R[2, 0], np.hypot(R[0, 0], R[1, 0])))
        if np.hypot(R[0, 0], R[1, 0]) > 1e-9:
            roll = float(np.arctan2(R[2, 1], R[2, 2]))
            yaw = float(np.arctan2(R[1, 0], R[0, 0]))
        else:
            roll = float(np.arctan2(-R[1, 2], R[1, 1]))
            yaw = 0.0
        return Pose(xyz=tuple(float(v) for v in origin[:3, 3]), rpy=(roll, pitch, yaw))
    xyz = tuple(float(x) for x in (origin.get("xyz", [0, 0, 0]) if isinstance(origin, dict) else getattr(origin, "xyz", [0, 0, 0])))
    rpy = tuple(float(x) for x in (origin.get("rpy", [0, 0, 0]) if isinstance(origin, dict) else getattr(origin, "rpy", [0, 0, 0])))
    return Pose(xyz=xyz, rpy=rpy)


def _geometry_from_yourdfpy(geom, mesh_dirs: Optional[List[str]] = None) -> Optional[Geometry]:
    """Convert a yourdfpy geometry object to our Geometry."""
    if geom is None:
        return None

    # yourdfpy geometry is usually under .geometry
    g = getattr(geom, "geometry", geom)

    if hasattr(g, "box") and g.box is not None:
        size = tuple(float(x) for x in g.box.size)
        return Box(size=size, origin=_pose_from_origin(getattr(geom, "origin", None)))

    if hasattr(g, "cylinder") and g.cylinder is not None:
        return Cylinder(
            radius=float(g.cylinder.radius),
            length=float(g.cylinder.length),
            origin=_pose_from_origin(getattr(geom, "origin", None)),
        )

    if hasattr(g, "sphere") and g.sphere is not None:
        return Sphere(
            radius=float(g.sphere.radius),
            origin=_pose_from_origin(getattr(geom, "origin", None)),
        )

    if hasattr(g, "mesh") and g.mesh is not None:
        filename = str(g.mesh.filename)
        scale = (1.0, 1.0, 1.0)
        if g.mesh.scale is not None:
            s = g.mesh.scale
            if len(s) == 3:
                scale = tuple(float(x) for x in s)
            else:
                scale = (float(s[0]), float(s[0]), float(s[0]))
        return MeshGeometry(
            filename=filename,
            scale=scale,
            origin=_pose_from_origin(getattr(geom, "origin", None)),
        )

    return None


def _inertial_from_yourdfpy(inertial) -> Optional[Inertial]:
    if inertial is None:
        return None
    mass = float(getattr(inertial, "mass", 0.0) or 0.0)
    origin = _pose_from_origin(getattr(inertial, "origin", None))
    inertia = getattr(inertial, "inertia", None)
    if inertia is None:
        tensor = InertiaTensor(1e-6, 0, 0, 1e-6, 0, 1e-6)
    elif isinstance(inertia, np.ndarray):
        tensor = InertiaTensor.from_matrix(inertia)
    else:
        tensor = InertiaTensor(
            ixx=float(getattr(inertia, "ixx", 0.0)),
            ixy=float(getattr(inertia, "ixy", 0.0)),
            ixz=float(getattr(inertia, "ixz", 0.0)),
            iyy=float(getattr(inertia, "iyy", 0.0)),
            iyz=float(getattr(inertia, "iyz", 0.0)),
            izz=float(getattr(inertia, "izz", 0.0)),
        )
    return Inertial(mass=mass, origin=origin, inertia=tensor)


def check_joints(path: Path) -> None:
    """Explain broken joint/link references, which yourdfpy reports cryptically."""
    from lxml import etree

    root = etree.parse(str(path)).getroot()
    if any(isinstance(e.tag, str) and e.tag.startswith("{http://www.ros.org/wiki/xacro}") for e in root.iter()):
        raise ValueError(
            f"{path.name} uses Xacro macros, which this app can't expand. "
            f"Convert it first: xacro {path.name} > robot.urdf"
        )
    links = [e.get("name") for e in root.findall("link")]
    problems = [f"link '{n}' is defined more than once" for n in sorted({n for n in links if links.count(n) > 1})]
    child_of: dict = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        for tag in ("parent", "child"):
            elem = joint.find(tag)
            link = elem.get("link") if elem is not None else None
            if link not in links:
                problems.append(f"joint '{name}' has {tag} '{link}', which is not a defined link")
            elif tag == "child":
                if link in child_of:
                    problems.append(f"link '{link}' is the child of two joints: '{child_of[link]}' and '{name}'")
                child_of[link] = name
    if problems:
        raise ValueError(f"{path.name} has broken joints: " + "; ".join(problems))


def load_urdf(
    path: str | Path,
    mesh_dirs: Optional[List[str]] = None,
) -> Robot:
    """
    Load a URDF file into our Robot domain model.

    Uses yourdfpy when available. Falls back to a minimal parser if needed.
    """
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"URDF not found: {path}")

    if yourdfpy is None:
        raise RuntimeError("yourdfpy is required. Install with: pip install yourdfpy")

    check_joints(path)

    # Load with yourdfpy
    urdf = yourdfpy.URDF.load(str(path))

    links: dict[str, Link] = {}
    for link_name, link_obj in urdf.link_map.items():
        visuals = []
        collisions = []

        for v in getattr(link_obj, "visuals", []) or []:
            geom = _geometry_from_yourdfpy(v, mesh_dirs)
            if geom:
                visuals.append(geom)

        for c in getattr(link_obj, "collisions", []) or []:
            geom = _geometry_from_yourdfpy(c, mesh_dirs)
            if geom:
                collisions.append(geom)

        inertial = _inertial_from_yourdfpy(getattr(link_obj, "inertial", None))

        links[link_name] = Link(
            name=link_name,
            visual=visuals,
            collision=collisions,
            inertial=inertial,
        )

    joints = []
    for jname, jobj in urdf.joint_map.items():
        origin = _pose_from_origin(getattr(jobj, "origin", None))
        axis = (0.0, 0.0, 1.0)
        if getattr(jobj, "axis", None) is not None:
            axis = tuple(float(x) for x in jobj.axis)
        joints.append(
            Joint(
                name=jname,
                joint_type=str(getattr(jobj, "type", "fixed")),
                parent=str(jobj.parent),
                child=str(jobj.child),
                origin=origin,
                axis=axis,
            )
        )

    robot = Robot(
        name=urdf.robot.name if hasattr(urdf, "robot") else path.stem,
        links=links,
        joints=joints,
    )

    # Keep raw XML for later surgical export
    try:
        from lxml import etree
        robot._source_xml = etree.parse(str(path))
    except Exception:
        robot._source_xml = None

    return robot
