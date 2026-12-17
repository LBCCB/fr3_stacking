from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

import numpy as np


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

try:
    from M1.kinematics import forward_kinematics, gravity, jacobian
    from M5.utils import pose_error
except ImportError:  # Fallback for running this file from unusual cwd values.
    M1_DIR = PROJECT_ROOT / "M1"
    if str(M1_DIR) not in sys.path:
        sys.path.insert(0, str(M1_DIR))
    from kinematics import forward_kinematics, gravity, jacobian
    from M5.utils import pose_error


def _as_vector(value: Any, size: int, name: str) -> np.ndarray:
    arr = np.asarray(value, dtype=np.float64)
    if arr.shape != (size,):
        raise ValueError(f"{name} must have shape ({size},), got {arr.shape}")
    return arr


def _as_pose(value: Any, name: str) -> np.ndarray:
    arr = np.asarray(value, dtype=np.float64)
    if arr.shape != (4, 4):
        raise ValueError(f"{name} must have shape (4, 4), got {arr.shape}")
    return arr


def _gain_matrix(gain: Any, size: int, name: str) -> np.ndarray:
    arr = np.asarray(gain, dtype=np.float64)
    if arr.shape == ():
        return float(arr) * np.eye(size, dtype=np.float64)
    if arr.shape == (size,):
        return np.diag(arr)
    if arr.shape == (size, size):
        return arr.copy()
    raise ValueError(
        f"{name} must be a scalar, shape ({size},), or shape ({size}, {size}); "
        f"got {arr.shape}"
    )


def _target_vector(
    target: dict,
    key: str,
    size: int,
    default: Optional[np.ndarray] = None,
) -> np.ndarray:
    if not isinstance(target, dict):
        raise ValueError("target must be a dict returned by a Trajectory object")
    if key not in target:
        if default is None:
            raise ValueError(f"target is missing required key {key!r}")
        return default.astype(np.float64, copy=True)
    return _as_vector(target[key], size, f"target[{key!r}]")


def _target_pose(target: dict, key: str = "pose") -> np.ndarray:
    if not isinstance(target, dict):
        raise ValueError("target must be a dict returned by a Trajectory object")
    if key not in target:
        raise ValueError(f"target is missing required key {key!r}")
    return _as_pose(target[key], f"target[{key!r}]")


def _import_mujoco():
    try:
        import mujoco
    except ImportError as exc:
        raise ImportError(
            "MuJoCo is required for mass_matrix() and coriolis_times_dq(). "
            "Install the official 'mujoco' Python package in the simulation env."
        ) from exc
    return mujoco


def _require_model_data(mj_model, mj_data, caller: str) -> None:
    if mj_model is None or mj_data is None:
        raise ValueError(f"{caller} requires both mj_model and mj_data")
    if getattr(mj_model, "nv", 0) < 7 or getattr(mj_model, "nq", 0) < 7:
        raise ValueError("MuJoCo model must expose at least 7 robot DoFs")


def _sync_mujoco_state(mj_model, mj_data, q: np.ndarray, dq: np.ndarray):
    mujoco = _import_mujoco()
    mj_data.qpos[:7] = q
    mj_data.qvel[:7] = dq
    mujoco.mj_forward(mj_model, mj_data)
    return mujoco


def mass_matrix(
    mj_model,
    mj_data,
    q: np.ndarray,
    dq: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Return the first 7x7 joint-space inertia matrix M(q) from MuJoCo."""
    _require_model_data(mj_model, mj_data, "mass_matrix")
    q = _as_vector(q, 7, "q")
    dq = np.zeros(7, dtype=np.float64) if dq is None else _as_vector(dq, 7, "dq")
    mujoco = _sync_mujoco_state(mj_model, mj_data, q, dq)

    M_full = np.zeros((mj_model.nv, mj_model.nv), dtype=np.float64)
    mujoco.mj_fullM(mj_model, M_full, mj_data.qM)
    return M_full[:7, :7].copy()


def coriolis_times_dq(mj_model, mj_data, q: np.ndarray, dq: np.ndarray) -> np.ndarray:
    """
    Return C(q, dq) @ dq for the first 7 joints using MuJoCo inverse dynamics.

    This follows the project split: run RNE with qacc=0 and subtract M1's
    gravity(q), so M1 remains the source of the gravity term.
    """
    _require_model_data(mj_model, mj_data, "coriolis_times_dq")
    q = _as_vector(q, 7, "q")
    dq = _as_vector(dq, 7, "dq")
    mujoco = _sync_mujoco_state(mj_model, mj_data, q, dq)

    old_qacc = mj_data.qacc.copy()
    try:
        mj_data.qacc[:] = 0.0
        qfrc = np.zeros(mj_model.nv, dtype=np.float64)
        try:
            mujoco.mj_rne(mj_model, mj_data, 0, qfrc)
        except (AttributeError, TypeError):
            mujoco.mj_inverse(mj_model, mj_data)
            qfrc[:] = mj_data.qfrc_inverse
    finally:
        mj_data.qacc[:] = old_qacc
        mujoco.mj_forward(mj_model, mj_data)

    return qfrc[:7].copy() - gravity(q)


class Controller:
    """Base class. A simulator should call compute() once per simulation step."""

    def __call__(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        target: dict,
        t: float,
        mj_model=None,
        mj_data=None,
    ) -> np.ndarray:
        return self.compute(q, dq, target, t, mj_model=mj_model, mj_data=mj_data)

    def compute(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        target: dict,
        t: float,
        mj_model=None,
        mj_data=None,
    ) -> np.ndarray:
        """
        Args:
            q: Current joint angles, shape (7,).
            dq: Current joint velocities, shape (7,).
            target: Output of Trajectory.__call__(t).
            t: Current simulation time.
            mj_model: Optional MuJoCo model for dynamics terms.
            mj_data: Optional MuJoCo data for dynamics terms.

        Returns:
            tau: Joint torque command, shape (7,), N*m.
        """
        raise NotImplementedError


class JointPDGravityController(Controller):
    """Joint-space PD controller with M1 gravity compensation."""

    def __init__(self, Kp: np.ndarray, Kd: np.ndarray):
        self.Kp = _gain_matrix(Kp, 7, "Kp")
        self.Kd = _gain_matrix(Kd, 7, "Kd")

    def compute(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        target: dict,
        t: float,
        mj_model=None,
        mj_data=None,
    ) -> np.ndarray:
        q = _as_vector(q, 7, "q")
        dq = _as_vector(dq, 7, "dq")
        q_des = _target_vector(target, "q", 7)
        dq_des = _target_vector(target, "dq", 7, np.zeros(7, dtype=np.float64))

        tau = self.Kp @ (q_des - q) + self.Kd @ (dq_des - dq) + gravity(q)
        return np.asarray(tau, dtype=np.float64)


class ComputedTorqueController(Controller):
    """Joint-space computed torque controller using MuJoCo M/C and M1 gravity."""

    def __init__(self, Kp: np.ndarray, Kd: np.ndarray):
        self.Kp = _gain_matrix(Kp, 7, "Kp")
        self.Kd = _gain_matrix(Kd, 7, "Kd")

    def compute(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        target: dict,
        t: float,
        mj_model=None,
        mj_data=None,
    ) -> np.ndarray:
        q = _as_vector(q, 7, "q")
        dq = _as_vector(dq, 7, "dq")
        q_des = _target_vector(target, "q", 7)
        dq_des = _target_vector(target, "dq", 7, np.zeros(7, dtype=np.float64))
        ddq_des = _target_vector(target, "ddq", 7, np.zeros(7, dtype=np.float64))

        M = mass_matrix(mj_model, mj_data, q, dq)
        c = coriolis_times_dq(mj_model, mj_data, q, dq)
        g = gravity(q)
        ddq_cmd = ddq_des + self.Kd @ (dq_des - dq) + self.Kp @ (q_des - q)
        tau = M @ ddq_cmd + c + g
        return np.asarray(tau, dtype=np.float64)


class CartesianImpedanceController(Controller):
    """Cartesian flange impedance controller with optional nullspace posture."""

    def __init__(
        self,
        Kp_cart: np.ndarray,
        Kd_cart: np.ndarray,
        Kp_null: Optional[np.ndarray] = None,
        q_nullspace_ref: Optional[np.ndarray] = None,
    ):
        self.Kp_cart = _gain_matrix(Kp_cart, 6, "Kp_cart")
        self.Kd_cart = _gain_matrix(Kd_cart, 6, "Kd_cart")
        self.Kp_null = None if Kp_null is None else _gain_matrix(Kp_null, 7, "Kp_null")
        self.q_nullspace_ref = (
            np.zeros(7, dtype=np.float64)
            if q_nullspace_ref is None
            else _as_vector(q_nullspace_ref, 7, "q_nullspace_ref")
        )

        if self.Kp_null is None:
            self.Kd_null = None
        else:
            # Critical damping for diagonal entries; off-diagonal stiffness is still allowed.
            diag = np.maximum(np.diag(self.Kp_null), 0.0)
            self.Kd_null = np.diag(2.0 * np.sqrt(diag))

    def compute(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        target: dict,
        t: float,
        mj_model=None,
        mj_data=None,
    ) -> np.ndarray:
        q = _as_vector(q, 7, "q")
        dq = _as_vector(dq, 7, "dq")
        pose_des = _target_pose(target, "pose")
        twist_des = _target_vector(target, "twist", 6, np.zeros(6, dtype=np.float64))
        acc_des = _target_vector(target, "acc", 6, np.zeros(6, dtype=np.float64))

        T_current = forward_kinematics(q)
        J = jacobian(q)
        twist_current = J @ dq
        x_err = pose_error(T_current, pose_des)
        dx_err = twist_des - twist_current

        # Unit task-space inertia feedforward for target["acc"], plus impedance terms.
        wrench = self.Kp_cart @ x_err + self.Kd_cart @ dx_err + acc_des
        tau = J.T @ wrench + gravity(q)

        if mj_model is not None and mj_data is not None:
            tau = tau + coriolis_times_dq(mj_model, mj_data, q, dq)

        if self.Kp_null is not None and self.Kd_null is not None:
            tau_null = (
                self.Kp_null @ (self.q_nullspace_ref - q)
                - self.Kd_null @ dq
            )
            null_projector = np.eye(7, dtype=np.float64) - J.T @ np.linalg.pinv(J.T)
            tau = tau + null_projector @ tau_null

        return np.asarray(tau, dtype=np.float64)


__all__ = [
    "Controller",
    "JointPDGravityController",
    "ComputedTorqueController",
    "CartesianImpedanceController",
    "coriolis_times_dq",
    "mass_matrix",
    "pose_error",
]
