r"""M2 · 数值逆解：Jacobian 伪逆迭代 + 阻尼最小二乘（DLS）。

与 ``INTERFACE_SPEC.md`` 第 2 节对齐。

接口
----
- ``inverse_kinematics`` — 主入口，返回 ``(q, info_dict)``
- ``ik_pinv_step`` / ``ik_dls_step`` — 单步函数（内部/调试用）
"""

from __future__ import annotations

import time
from typing import Any

import numpy as np

from M1.kinematics import forward_kinematics, jacobian
from M5.utils import pose_error

# FR3 关节限位（Franka Research 3 规格，弧度）
FRANKA_Q_MIN = np.array([-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159])
FRANKA_Q_MAX = np.array([2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159])


class IKConvergenceError(RuntimeError):
    """IK 在最大迭代次数内未收敛时抛出（仅 strict 模式下）。"""

    def __init__(
        self,
        q_last: np.ndarray,
        pos_err: float,
        rot_err: float,
        iters: int,
        *,
        msg: str = "",
    ) -> None:
        self.q_last = q_last
        self.pos_err = pos_err
        self.rot_err = rot_err
        self.iters = iters
        super().__init__(
            msg
            or (
                f"IK 未收敛：迭代 {iters} 次后 "
                f"pos_err={pos_err:.2e}, rot_err={rot_err:.2e}"
            )
        )


def _task_error_and_jacobian(
    q: np.ndarray,
    T_des: np.ndarray,
    *,
    position_only: bool,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """当前 q 下：FK 得 T，再算任务误差 e 与雅可比 J。"""
    q = np.asarray(q, dtype=np.float64).reshape(7)
    T = forward_kinematics(q)
    if position_only:
        e = T_des[:3, 3] - T[:3, 3]
        J = jacobian(q)[:3, :]
    else:
        e = pose_error(T, T_des)
        J = jacobian(q)
    return q, e, J


def ik_pinv_step(
    q: np.ndarray,
    T_des: np.ndarray,
    *,
    rcond: float = 1e-4,
    step_scale: float = 1.0,
    position_only: bool = False,
) -> tuple[np.ndarray, np.ndarray]:
    r"""伪逆一步：:math:`\Delta q = J^+ e`（``lstsq``），:math:`q \leftarrow q + \alpha \Delta q`。"""
    q, e, J = _task_error_and_jacobian(q, T_des, position_only=position_only)
    dq, *_ = np.linalg.lstsq(J, e, rcond=rcond)
    return q + step_scale * dq, e


def ik_dls_step(
    q: np.ndarray,
    T_des: np.ndarray,
    *,
    damping: float,
    step_scale: float = 1.0,
    position_only: bool = False,
) -> tuple[np.ndarray, np.ndarray]:
    r"""DLS 一步：:math:`\Delta q = J^\top(J J^\top + \lambda^2 I)^{-1} e`。"""
    if damping <= 0.0:
        raise ValueError("damping (λ) 必须为正标量")
    q, e, J = _task_error_and_jacobian(q, T_des, position_only=position_only)
    m = J.shape[0]
    aat = J @ J.T + (damping * damping) * np.eye(m, dtype=np.float64)
    x = np.linalg.solve(aat, np.asarray(e, dtype=np.float64).reshape(m))
    dq = J.T @ x
    return q + step_scale * dq, e


def _split_rot_err(e6: np.ndarray) -> tuple[float, float]:
    """从 6 维误差 [Δp; ω] 中分解位置误差 (m) 与旋转误差 (rad)。"""
    return float(np.linalg.norm(e6[:3])), float(np.linalg.norm(e6[3:]))


def inverse_kinematics(
    target_pose: np.ndarray,
    q_init: np.ndarray,
    method: str = "dls",
    max_iter: int = 200,
    tol_pos: float = 1e-4,
    tol_rot: float = 1e-3,
    *,
    damping: float = 0.05,
    rcond: float = 1e-4,
    step_scale: float = 0.55,
    position_only: bool = False,
    strict: bool = False,
    joint_limits: tuple[np.ndarray, np.ndarray] | None = None,
) -> tuple[np.ndarray, dict[str, Any]]:
    r"""求解 FR3 的逆运动学（目标位姿为 flange，world frame）。"""
    T_des = np.asarray(target_pose, dtype=np.float64).reshape(4, 4)
    q = np.asarray(q_init, dtype=np.float64).reshape(7).copy()
    t_start = time.perf_counter()
    it = 0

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
            raise ValueError(f"未知 method: {method!r}，应为 'pinv' 或 'dls'")

        q = q + step_scale * dq
        if joint_limits is not None:
            np.clip(q, joint_limits[0], joint_limits[1], out=q)

        pos_err, rot_err = _split_rot_err(e6) if not position_only else (
            float(np.linalg.norm(e6[:3])), 0.0
        )
        if pos_err < tol_pos and rot_err < tol_rot:
            break

    elapsed = time.perf_counter() - t_start
    if joint_limits is not None:
        np.clip(q, joint_limits[0], joint_limits[1], out=q)
    e_final = pose_error(forward_kinematics(q), T_des)
    pos_err, rot_err = _split_rot_err(e_final)
    converged = pos_err < tol_pos and rot_err < tol_rot

    if strict and not converged:
        raise IKConvergenceError(q, pos_err, rot_err, it + 1)

    info: dict[str, Any] = {
        "converged": converged,
        "iters": it + 1,
        "pos_err": pos_err,
        "rot_err": rot_err,
        "time": elapsed,
    }
    return q, info
