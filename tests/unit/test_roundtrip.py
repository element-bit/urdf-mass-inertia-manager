import xml.etree.ElementTree as ET

from urdf_mim.app import RobotManager


def values(path):
    link = ET.parse(path).getroot().find("link")
    i = link.find("inertial")
    return (
        [float(i.find("mass").get("value"))]
        + [float(v) for v in i.find("origin").get("xyz").split()]
        + [float(i.find("inertia").get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")]
    )


def test_load_and_export_keep_every_value(robot_file, tmp_path):
    out = tmp_path / "out.urdf"
    mgr = RobotManager.load(robot_file)
    mgr.export(out)
    assert values(out) == values(robot_file)
    assert mgr.robot.joints[0].origin.xyz == (0, 0, 0.5)
