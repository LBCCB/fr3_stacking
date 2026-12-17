import numpy as np

from M1.kinematics import forward_kinematics
from M2.ik import inverse_kinematics
from M2.null_space import inverse_kinematics_with_nullspace
from M5.utils import pose_error


def test_dls_ik_roundtrip():
    q_ref = np.array([0.0, -0.35, 0.4, -1.35, 0.05, 1.55, -0.25])
    T = forward_kinematics(q_ref).copy()
    T[:3, 3] += np.array([0.02, -0.015, 0.01])
    q, info = inverse_kinematics(T, np.zeros(7), method="dls")
    assert info["converged"]
    e = pose_error(forward_kinematics(q), T)
    assert np.linalg.norm(e[:3]) < 1e-4
    assert np.linalg.norm(e[3:]) < 1e-3


def test_pinv_ik_roundtrip():
    q_ref = np.array([0.0, -0.35, 0.4, -1.35, 0.05, 1.55, -0.25])
    T = forward_kinematics(q_ref).copy()
    T[:3, 3] += np.array([0.01, -0.01, 0.005])
    q, info = inverse_kinematics(T, np.zeros(7), method="pinv")
    assert info["converged"]
    e = pose_error(forward_kinematics(q), T)
    assert np.linalg.norm(e[:3]) < 1e-4
    assert np.linalg.norm(e[3:]) < 1e-3


def test_nullspace_preserves_pose():
    T_target = forward_kinematics(np.array([0.0, -0.35, 0.4, -1.35, 0.05, 1.55, -0.25]))
    q_init = np.zeros(7)
    q_pref = np.array([0.0, -0.5, 0.0, -1.8, 0.0, 2.0, 0.7])
    q, info = inverse_kinematics_with_nullspace(
        T_target, q_init, q_pref, nullspace_gain=0.2
    )
    assert info["converged"]
    e = pose_error(forward_kinematics(q), T_target)
    assert np.linalg.norm(e[:3]) < 1e-4
    assert np.linalg.norm(e[3:]) < 1e-3
