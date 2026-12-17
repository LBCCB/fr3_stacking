"""
utils.py - 公共工具函数

位姿表示约定 (来自 INTERFACE_SPEC v5):
  - 标准位姿 = 4x4 齐次变换矩阵 T (np.ndarray, shape (4,4), float64)
  - 四元数 = (w, x, y, z) 顺序, 与 MuJoCo 一致

公共接口里位姿一律用 4x4 矩阵传递。
内部转换用本模块的工具函数,不让 (pos, quat) 元组从公共接口里漏出去。
"""
from __future__ import annotations

import numpy as np


# ============================================================
# 四元数顺序转换
# ============================================================

def quat_wxyz_to_xyzw(q: np.ndarray) -> np.ndarray:
    """MuJoCo 风格 (w,x,y,z) -> SciPy 风格 (x,y,z,w)."""
    q = np.asarray(q, dtype=np.float64)
    if q.shape != (4,):
        raise ValueError(f"quat must have shape (4,), got {q.shape}")
    return np.array([q[1], q[2], q[3], q[0]], dtype=np.float64)


def quat_xyzw_to_wxyz(q: np.ndarray) -> np.ndarray:
    """SciPy 风格 (x,y,z,w) -> MuJoCo 风格 (w,x,y,z)."""
    q = np.asarray(q, dtype=np.float64)
    if q.shape != (4,):
        raise ValueError(f"quat must have shape (4,), got {q.shape}")
    return np.array([q[3], q[0], q[1], q[2]], dtype=np.float64)


# ============================================================
# 旋转矩阵 / 四元数 / 齐次矩阵 互转
# ============================================================

def quat_wxyz_to_mat(q: np.ndarray) -> np.ndarray:
    """单位四元数 (w,x,y,z) -> 3x3 旋转矩阵.

    手写实现, 避免依赖 SciPy / MuJoCo, 这样 utils.py 是纯 NumPy 模块.
    """
    q = np.asarray(q, dtype=np.float64)
    if q.shape != (4,):
        raise ValueError(f"quat must have shape (4,), got {q.shape}")
    # 归一化, 防止数值漂移
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError("quat has zero norm")
    w, x, y, z = q / n

    # 标准公式
    R = np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - z*w),     2*(x*z + y*w)],
        [    2*(x*y + z*w), 1 - 2*(x*x + z*z),     2*(y*z - x*w)],
        [    2*(x*z - y*w),     2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ], dtype=np.float64)
    return R


def mat_to_quat_wxyz(R: np.ndarray) -> np.ndarray:
    """3x3 旋转矩阵 -> 单位四元数 (w,x,y,z).

    使用 Shepperd 方法 (数值稳定, 处理各种符号情况).
    """
    R = np.asarray(R, dtype=np.float64)
    if R.shape != (3, 3):
        raise ValueError(f"R must have shape (3, 3), got {R.shape}")

    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)  # s = 4*w
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])  # s = 4*x
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])  # s = 4*y
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])  # s = 4*z
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    q = np.array([w, x, y, z], dtype=np.float64)
    # 规约 w >= 0 (四元数的双覆盖, 让表示唯一)
    if q[0] < 0:
        q = -q
    return q


def posquat_to_mat(pos: np.ndarray, quat: np.ndarray) -> np.ndarray:
    """(pos[3], quat_wxyz[4]) -> 4x4 齐次矩阵."""
    pos = np.asarray(pos, dtype=np.float64)
    if pos.shape != (3,):
        raise ValueError(f"pos must have shape (3,), got {pos.shape}")
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quat_wxyz_to_mat(quat)
    T[:3, 3] = pos
    return T


def mat_to_posquat(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """4x4 齐次矩阵 -> (pos[3], quat_wxyz[4])."""
    T = np.asarray(T, dtype=np.float64)
    if T.shape != (4, 4):
        raise ValueError(f"T must have shape (4, 4), got {T.shape}")
    pos = T[:3, 3].copy()
    quat = mat_to_quat_wxyz(T[:3, :3])
    return pos, quat


# ============================================================
# 位姿误差 (给 IK / 控制器用)
# ============================================================

def _so3_log(R: np.ndarray) -> np.ndarray:
    """SO(3) 对数映射: R -> 轴角向量 (3,).

    与 M4 controllers.py 中的实现保持一致 (公共定义放这里, 减少重复)。
    """
    R = np.asarray(R, dtype=np.float64)
    q = mat_to_quat_wxyz(R)
    q_norm = np.linalg.norm(q)
    if q_norm < 1e-12:
        return np.zeros(3, dtype=np.float64)
    q = q / q_norm
    if q[0] < 0.0:
        q = -q

    w = float(np.clip(q[0], -1.0, 1.0))
    v = q[1:4]
    v_norm = np.linalg.norm(v)
    if v_norm < 1e-12:
        return 2.0 * v

    theta = 2.0 * np.arctan2(v_norm, w)
    return theta * v / v_norm


def pose_error(T_current: np.ndarray, T_target: np.ndarray) -> np.ndarray:
    """
    Returns: shape (6,), [pos_err(3), rot_err(3)]

    rot_err = log(R_target @ R_current.T) 对应的轴角向量,
    指向从 current orientation 到 target orientation 的旋转方向 (world frame).
    """
    T_current = np.asarray(T_current, dtype=np.float64)
    T_target = np.asarray(T_target, dtype=np.float64)
    if T_current.shape != (4, 4) or T_target.shape != (4, 4):
        raise ValueError("T_current and T_target must have shape (4, 4)")
    pos_err = T_target[:3, 3] - T_current[:3, 3]
    rot_err = _so3_log(T_target[:3, :3] @ T_current[:3, :3].T)
    return np.concatenate([pos_err, rot_err]).astype(np.float64)


__all__ = [
    "quat_wxyz_to_xyzw", "quat_xyzw_to_wxyz",
    "quat_wxyz_to_mat", "mat_to_quat_wxyz",
    "posquat_to_mat", "mat_to_posquat",
    "pose_error",
]
