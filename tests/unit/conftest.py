import pytest

INERTIAL = (
    '<inertial><origin xyz="0.1 0.02 0.3" rpy="0 0 0"/><mass value="2"/>'
    '<inertia ixx="4.4983E-05" ixy="7.98E-07" ixz="0" iyy="4.4158E-05" iyz="0" izz="3.0524E-05"/></inertial>'
)
BOX = '<collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>'


@pytest.fixture
def robot_file(tmp_path):
    path = tmp_path / "robot.urdf"
    path.write_text(
        f'<robot name="r"><link name="a">{INERTIAL}{BOX}</link><link name="b">{BOX}</link>'
        '<joint name="j" type="fixed"><origin xyz="0 0 0.5"/>'
        '<parent link="a"/><child link="b"/></joint></robot>'
    )
    return path
