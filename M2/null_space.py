r"""零空间投影：利用冗余自由度做次级任务，不影响末端位姿。

与 ``INTERFACE_SPEC.md`` 第 2.2 节对齐。
"""

from __future__ import annotations

import time
from collections.abc import Callable
from typing import Any

import numpy as np

from M1.kinematics import forward_kinematics, jacobian
from M5.utils import pose_error


def null_space_projector(J: np.ndarray, rcond: float = 1e-4) -> np.ndarray:
    r"""零空间投影矩阵 :math:`N = I - J^+ J`."""
    n = J.shape[1]
    Jpinv = np.linalg.pinv(J, rcond=rcond)
    return np.eye(n, dtype=np.float64) - Jpinv @ J


def joint_limit_repulsion(
    q: np.ndarray,
    q_min: np.ndarray,
    q_max: np.ndarray,
    margin: float = 0.1,
) -> np.ndarray:
    """关节限位排斥速度：当关节接近限位时生成推离速度。"""
    v = np.zeros_like(q)
    for i in range(len(q)):
        d_low = q[i] - q_min[i]
        d_high = q_max[i] - q[i]
        if 0.0 < d_low < margin:
            v[i] = (1.0 / d_low - 1.0 / margin) * margin
        elif 0.0 < d_high < margin:
            v[i] = -(1.0 / d_high - 1.0 / margin) * margin
    return v


def manipulability(q: np.ndarray) -> float:
    r"""可操作度 :math:`w(q) = \sqrt{\det(J J^\top)}`。"""
    J = jacobian(q)
    d = float(np.linalg.det(J @ J.T))
    return float(np.sqrt(max(d, 0.0)))


def manipulability_gradient(q: np.ndarray, eps: float = 1e-6) -> np.ndarray:
    """可操作度梯度 :math:`\nabla w(q)`（数值微分）。"""
    w0 = manipulability(q)
    grad = np.zeros(7, dtype=np.float64)
    for i in range(7):
        qp = q.copy()
        qp[i] += eps
        grad[i] = (manipulability(qp) - w0) / eps
    return grad


def _compute_nullspace_push(
    q: np.ndarray,
    objectives: list[tuple[Callable[[np.ndarray], np.ndarray], float]],
    *,
    rcond: float,
) -> np.ndarray:
    if not objectives:
        return np.zeros(7, dtype=np.float64)

    J = jacobian(q)
    N = null_space_projector(J, rcond=rcond)

    v = np.zeros(7, dtype=np.float64)
    for fn, weight in objectives:
        v = v + weight * fn(q)
    return N @ v


def inverse_kinematics_with_nullspace(
    target_pose: np.ndarray,
    q_init: np.ndarray,
    q_preferred: np.ndarray,
    nullspace_gain: float = 0.1,
    **kwargs: Any,
) -> tuple[np.ndarray, dict[str, Any]]:
    r"""带零空间投影的迭代逆解，在零空间里把 q 拉向 q_preferred。"""
    joint_limits = kwargs.pop("joint_limits", None)
    joint_limit_margin = kwargs.pop("joint_limit_margin", 0.1)
    joint_limit_gain = kwargs.pop("joint_limit_gain", 0.1)
    manipulability_gain = kwargs.pop("manipulability_gain", 0.0)
    method = kwargs.pop("method", "dls")
    damping = kwargs.pop("damping", 0.05)
    max_iter = kwargs.pop("max_iter", 200)
    tol_pos = kwargs.pop("tol_pos", 1e-4)
    tol_rot = kwargs.pop("tol_rot", 1e-3)
    rcond = kwargs.pop("rcond", 1e-4)
    step_scale = kwargs.pop("step_scale", 0.55)
    position_only = kwargs.pop("position_only", False)
    if kwargs:
        raise TypeError(f"未知关键字参数: {sorted(kwargs)}")

    T_des = np.asarray(target_pose, dtype=np.float64).reshape(4, 4)
    q = np.asarray(q_init, dtype=np.float64).reshape(7).copy()
    q_pref = np.asarray(q_preferred, dtype=np.float64).reshape(7)
    t_start = time.perf_counter()
    it = 0

    objectives: list[tuple[Callable[[np.ndarray], np.ndarray], float]] = [
        (lambda qq: q_pref - qq, nullspace_gain),
    ]

    if joint_limits is not None:
        q_min, q_max = joint_limits
        objectives.append((
            lambda qq: joint_limit_repulsion(qq, q_min, q_max, joint_limit_margin),
            joint_limit_gain,
        ))

    if manipulability_gain > 0.0:
        objectives.append((manipulability_gradient, manipulability_gain))

    for it in range(max_iter):
        T = forward_kinematics(q)
        e6 = pose_error(T, T_des)
        J = jacobian(q)

        e = e6[:3] if position_only else e6
        Jp = J[:3, :] if position_only else J

        if method == "pinv":
            dq, *_ = np.linalg.lstsq(Jp, e, rcond=rcond)
        elif method == "dls":
            if damping <= 0.0:
                raise ValueError("damping (λ) 必须为正标量")
            m = Jp.shape[0]
            aat = Jp @ Jp.T + (damping * damping) * np.eye(m, dtype=np.float64)
            x = np.linalg.solve(aat, np.asarray(e, dtype=np.float64).reshape(m))
            dq = Jp.T @ x
        else:
            raise ValueError(f"未知 method: {method!r}")

        dq_null = _compute_nullspace_push(q, objectives, rcond=rcond)
        q = q + step_scale * dq + dq_null
        if joint_limits is not None:
            np.clip(q, joint_limits[0], joint_limits[1], out=q)

        e6_check = pose_error(forward_kinematics(q), T_des)
        pos_err = float(np.linalg.norm(e6_check[:3]))
        rot_err = float(np.linalg.norm(e6_check[3:]))
        if pos_err < tol_pos and rot_err < tol_rot:
            break

    if joint_limits is not None:
        np.clip(q, joint_limits[0], joint_limits[1], out=q)
    e_final = pose_error(forward_kinematics(q), T_des)
    pos_err = float(np.linalg.norm(e_final[:3]))
    rot_err = float(np.linalg.norm(e_final[3:]))
    elapsed = time.perf_counter() - t_start

    info: dict[str, Any] = {
        "converged": pos_err < tol_pos and rot_err < tol_rot,
        "iters": it + 1,
        "pos_err": pos_err,
        "rot_err": rot_err,
        "time": elapsed,
    }
    return q, info
