import xml.etree.ElementTree as ET

from urdf_mim.app import RobotManager


def test_undo_and_redo(robot_file):
    mgr = RobotManager.load(robot_file)
    original = mgr.robot.links["a"].inertial
    mgr.set_mass("a", 99)
    assert mgr.undo() and mgr.robot.links["a"].inertial == original
    assert mgr.redo() and mgr.robot.links["a"].inertial.mass == 99
    mgr.undo()
    mgr.set_mass("a", 5)
    assert mgr.redo() is None  # a new edit clears redo


def test_bulk_change_is_one_step(robot_file, tmp_path):
    mgr = RobotManager.load(robot_file)
    mgr.recompute(density=1000)
    out = tmp_path / "out.urdf"
    mgr.export(out)
    mgr.undo()
    assert not mgr.undo_stack
    mgr.export(out)
    links = ET.parse(out).getroot().findall("link")
    assert links[1].find("inertial") is None
