import numpy as np

from urdf_mim.domain.inertia import Pose


def test_pose_stores_plain_floats():
    pose = Pose(xyz=np.array([1.0, 2.0, 3.0]))
    assert str(pose.xyz) == "(1.0, 2.0, 3.0)"
