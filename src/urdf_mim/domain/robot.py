"""Robot, Link and Joint domain objects."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

from .geometry import Geometry
from .inertia import Inertial, Pose
from .material import MaterialAssignment


@dataclass
class Joint:
    name: str
    joint_type: str  # fixed, revolute, continuous, prismatic, floating, planar
    parent: str
    child: str
    origin: Pose = field(default_factory=Pose)
    axis: tuple[float, float, float] = (0.0, 0.0, 1.0)


@dataclass
class Link:
    name: str
    visual: List[Geometry] = field(default_factory=list)
    collision: List[Geometry] = field(default_factory=list)
    inertial: Optional[Inertial] = None
    material_assignment: Optional[MaterialAssignment] = None

    def geometries_for_inertia(self) -> List[Geometry]:
        """Prefer collision geometry; fall back to visual."""
        if self.collision:
            return self.collision
        return self.visual


@dataclass
class Robot:
    name: str
    links: Dict[str, Link] = field(default_factory=dict)
    joints: List[Joint] = field(default_factory=list)
    # Keep original XML tree for surgical export
    _source_xml: Optional[object] = field(default=None, repr=False)

    def total_mass(self) -> float:
        return sum(
            (lnk.inertial.mass if lnk.inertial else 0.0)
            for lnk in self.links.values()
        )

    def summary(self) -> str:
        lines = [f"Robot: {self.name}", f"Links: {len(self.links)}", f"Joints: {len(self.joints)}"]
        lines.append(f"Total mass: {self.total_mass():.4f} kg")
        lines.append("-" * 60)
        for name, link in sorted(self.links.items()):
            if link.inertial:
                m = link.inertial.mass
                com = link.inertial.origin.xyz
                I = link.inertial.inertia
                lines.append(
                    f"  {name:22s} mass={m:8.4f} kg  "
                    f"CoM=({com[0]:7.4f},{com[1]:7.4f},{com[2]:7.4f})  "
                    f"Ixx={I.ixx:.5g} Iyy={I.iyy:.5g} Izz={I.izz:.5g}"
                )
            else:
                lines.append(f"  {name:25s}  (no inertial)")
        return "\n".join(lines)
