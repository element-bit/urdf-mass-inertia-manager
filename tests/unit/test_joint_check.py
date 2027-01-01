import pytest

from urdf_mim.parsers.urdf_parser import load_urdf


def test_missing_child_link_is_named(tmp_path):
    path = tmp_path / "bad.urdf"
    path.write_text(
        '<robot name="r"><link name="a"/>'
        '<joint name="j1" type="fixed"><parent link="a"/><child link="b"/></joint></robot>'
    )
    with pytest.raises(ValueError, match="joint 'j1' has child 'b'"):
        load_urdf(path)


def test_xacro_macros_are_refused(tmp_path):
    path = tmp_path / "bot.xacro"
    path.write_text(
        '<robot name="r" xmlns:xacro="http://www.ros.org/wiki/xacro">'
        '<xacro:include filename="arm.xacro"/><link name="a"/></robot>'
    )
    with pytest.raises(ValueError, match="Xacro macros"):
        load_urdf(path)
