"""Split a robot into one Xacro file per link, joined by a main file."""

from __future__ import annotations

import io
import re
import tempfile
import zipfile
from pathlib import Path

from lxml import etree

from urdf_mim.domain.robot import Robot
from urdf_mim.services.exporter import export_urdf

XACRO_NS = "http://www.ros.org/wiki/xacro"


def _document(name: str | None = None) -> etree._Element:
    root = etree.Element("robot", nsmap={"xacro": XACRO_NS})
    if name:
        root.set("name", name)
    return root


def _xml(root: etree._Element) -> bytes:
    etree.indent(root)
    return etree.tostring(root, xml_declaration=True, encoding="UTF-8", pretty_print=True)


def export_xacro_zip(robot: Robot, urdf_name: str = "robot") -> bytes:
    """Zip of <urdf_name>.urdf.xacro and links/<link>.xacro with the current inertials.

    Each link file also holds the joint that attaches the link to its parent.
    Robot-wide elements (materials, gazebo, transmissions) stay in the main file.
    """
    with tempfile.TemporaryDirectory() as folder:
        path = export_urdf(robot, Path(folder) / "robot.urdf")
        source = etree.parse(str(path), etree.XMLParser(remove_blank_text=True)).getroot()

    joints = {}
    for joint in source.findall("joint"):
        joints[joint.find("child").get("link")] = joint

    main = _document(source.get("name"))
    for element in list(source):
        if element.tag not in ("link", "joint"):
            main.append(element)

    files, used = {}, set()
    for link in source.findall("link"):
        name = link.get("name")
        stem = base = re.sub(r"[^\w.-]", "_", name)
        count = 2
        while stem.lower() in used:  # Windows file names ignore case
            stem, count = f"{base}_{count}", count + 1
        used.add(stem.lower())

        part = _document()
        part.append(link)
        if name in joints:
            part.append(joints[name])
        files[f"links/{stem}.xacro"] = _xml(part)
        etree.SubElement(main, f"{{{XACRO_NS}}}include").set("filename", f"links/{stem}.xacro")

    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w", zipfile.ZIP_DEFLATED) as archive:
        archive.writestr(f"{urdf_name}.urdf.xacro", _xml(main))
        for file_name, data in files.items():
            archive.writestr(file_name, data)
    return buffer.getvalue()
