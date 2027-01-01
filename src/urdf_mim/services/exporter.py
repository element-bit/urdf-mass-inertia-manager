"""Export updated inertial properties back into a URDF file."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
from typing import Optional

from lxml import etree

from urdf_mim.domain.robot import Robot


def _format_float(x: float, precision: int = 8) -> str:
    # Significant digits, so tiny inertias are not rounded away
    return f"{float(x):.{precision}g}"


def export_urdf(
    robot: Robot,
    output_path: str | Path,
    original_path: Optional[str | Path] = None,
) -> Path:
    """
    Write a URDF with updated <inertial> blocks.

    If the original XML tree is available it is modified surgically.
    Otherwise a minimal URDF is generated.
    """
    output_path = Path(output_path)

    if robot._source_xml is not None:
        tree = deepcopy(robot._source_xml)  # undone edits must not linger
        root = tree.getroot()

        for link_elem in root.findall("link"):
            name = link_elem.get("name")
            if name not in robot.links:
                continue
            link = robot.links[name]
            if link.inertial is None:
                continue

            # Remove existing inertial
            for old in link_elem.findall("inertial"):
                link_elem.remove(old)

            iner = link.inertial
            inertial_elem = etree.SubElement(link_elem, "inertial")

            origin = etree.SubElement(inertial_elem, "origin")
            origin.set(
                "xyz",
                f"{_format_float(iner.origin.xyz[0])} {_format_float(iner.origin.xyz[1])} {_format_float(iner.origin.xyz[2])}",
            )
            origin.set(
                "rpy",
                f"{_format_float(iner.origin.rpy[0])} {_format_float(iner.origin.rpy[1])} {_format_float(iner.origin.rpy[2])}",
            )

            mass_elem = etree.SubElement(inertial_elem, "mass")
            mass_elem.set("value", _format_float(iner.mass))

            inertia_elem = etree.SubElement(inertial_elem, "inertia")
            I = iner.inertia
            inertia_elem.set("ixx", _format_float(I.ixx))
            inertia_elem.set("ixy", _format_float(I.ixy))
            inertia_elem.set("ixz", _format_float(I.ixz))
            inertia_elem.set("iyy", _format_float(I.iyy))
            inertia_elem.set("iyz", _format_float(I.iyz))
            inertia_elem.set("izz", _format_float(I.izz))

        tree.write(
            str(output_path),
            pretty_print=True,
            xml_declaration=True,
            encoding="UTF-8",
        )
    else:
        # Minimal fallback writer
        root = etree.Element("robot", name=robot.name)
        for name, link in robot.links.items():
            link_elem = etree.SubElement(root, "link", name=name)
            if link.inertial:
                iner = link.inertial
                inertial_elem = etree.SubElement(link_elem, "inertial")
                origin = etree.SubElement(inertial_elem, "origin")
                origin.set("xyz", " ".join(_format_float(x) for x in iner.origin.xyz))
                origin.set("rpy", " ".join(_format_float(x) for x in iner.origin.rpy))
                mass_elem = etree.SubElement(inertial_elem, "mass")
                mass_elem.set("value", _format_float(iner.mass, 6))
                inertia_elem = etree.SubElement(inertial_elem, "inertia")
                I = iner.inertia
                for attr in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
                    inertia_elem.set(attr, _format_float(getattr(I, attr)))

        tree = etree.ElementTree(root)
        tree.write(
            str(output_path),
            pretty_print=True,
            xml_declaration=True,
            encoding="UTF-8",
        )

    return output_path
