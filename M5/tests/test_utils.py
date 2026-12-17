"""utils.py 边界测试."""
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))

from M5.utils import _so3_log, pose_error


def axis_angle_to_mat(axis, theta):
    axis = np.asarray(axis, dtype=np.float64)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    K = np.array([
        [0.0, -z, y],
        [z, 0.0, -x],
        [-y, x, 0.0],
    ], dtype=np.float64)
    return np.eye(3, dtype=np.float64) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)


def assert_rotvec_close(actual, axis, theta, atol=1e-8):
    expected = np.asarray(axis, dtype=np.float64)
    expected = expected / np.linalg.norm(expected) * theta
    np.testing.assert_allclose(actual, expected, atol=atol, rtol=0.0)


def test_so3_log_near_pi_preserves_axis_sign():
    theta = np.pi - 1e-6
    cases = [
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
        [1.0, 2.0, -3.0],
    ]

    for axis in cases:
        R = axis_angle_to_mat(axis, theta)
        assert_rotvec_close(_so3_log(R), axis, theta)


def test_so3_log_exact_pi_accepts_either_axis_sign():
    theta = np.pi
    cases = [
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
        [1.0, 2.0, -3.0],
    ]

    for axis in cases:
        R = axis_angle_to_mat(axis, theta)
        rotvec = _so3_log(R)
        expected = np.asarray(axis, dtype=np.float64)
        expected = expected / np.linalg.norm(expected) * theta
        assert (
            np.allclose(rotvec, expected, atol=1e-8, rtol=0.0)
            or np.allclose(rotvec, -expected, atol=1e-8, rtol=0.0)
        )


def test_so3_log_small_angle_limit():
    axis = np.array([1.0, 2.0, -3.0], dtype=np.float64)
    theta = 1e-10
    R = axis_angle_to_mat(axis, theta)
    assert_rotvec_close(_so3_log(R), axis, theta, atol=1e-12)


def test_pose_error_uses_so3_log_direction():
    theta = np.pi - 1e-6
    T_current = np.eye(4, dtype=np.float64)
    T_target = np.eye(4, dtype=np.float64)
    T_target[:3, :3] = axis_angle_to_mat([-1.0, 0.0, 0.0], theta)

    err = pose_error(T_current, T_target)
    assert_rotvec_close(err[3:], [-1.0, 0.0, 0.0], theta)
