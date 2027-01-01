import io
import zipfile

from urdf_mim.app import RobotManager
from urdf_mim.services.xacro_exporter import export_xacro_zip


def test_one_file_per_link(robot_file):
    data = export_xacro_zip(RobotManager.load(robot_file).robot)
    archive = zipfile.ZipFile(io.BytesIO(data))
    assert sorted(archive.namelist()) == ["links/a.xacro", "links/b.xacro", "robot.urdf.xacro"]
    assert b'<joint name="j"' in archive.read("links/b.xacro")


def test_main_file_takes_the_urdf_name(robot_file):
    mgr = RobotManager.load(robot_file)  # robot.urdf, robot name "r"
    assert mgr.name == "robot"
    named = robot_file.rename(robot_file.with_name("raven.urdf"))
    mgr = RobotManager.load(named)
    data = export_xacro_zip(mgr.robot, mgr.name)
    assert "raven.urdf.xacro" in zipfile.ZipFile(io.BytesIO(data)).namelist()
