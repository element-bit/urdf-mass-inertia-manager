from pathlib import Path

from urdf_mim.ui.folders import clean_path, find_mesh_dirs, find_urdfs

def test_scan_robot_folder(tmp_path):
    (tmp_path / "meshes").mkdir()
    (tmp_path / "meshes" / "part.STL").write_text("")
    (tmp_path / "robot.urdf").write_text("")
    assert find_urdfs(str(tmp_path)) == [tmp_path / "robot.urdf"]
    assert find_mesh_dirs(str(tmp_path)) == [tmp_path / "meshes"]


def test_empty_and_quoted_paths():
    assert find_urdfs("") == []
    assert clean_path(' "C:\\robot" ') == "C:\\robot"
