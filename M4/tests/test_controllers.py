from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np


PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from M1.kinematics import forward_kinematics, gravity
from M4.controllers import (
    CartesianImpedanceController,
    ComputedTorqueController,
    JointPDGravityController,
    coriolis_times_dq,
    mass_matrix,
)
from M5.scene import HOME_QPOS_ARM
from M5.simulator import Simulator


HAND_XML = PROJECT_ROOT / "assets" / "fr3_with_hand.xml"
SCENE_XML = PROJECT_ROOT / "assets" / "scene.xml"

JOINT_KP = np.array([80, 80, 60, 60, 30, 20, 10.0], dtype=np.float64)
JOINT_KD = np.array([12, 12, 10, 10, 6, 4, 2.0], dtype=np.float64)
CART_KP = np.array([250, 250, 250, 20, 20, 20.0], dtype=np.float64)
CART_KD = np.array([35, 35, 35, 6, 6, 6.0], dtype=np.float64)


def _make_hand_model_data():
    model = mujoco.MjModel.from_xml_path(str(HAND_XML))
    data = mujoco.MjData(model)
    return model, data


def _reset_arm_state(model, data, q, dq=None, ddq=None):
    data.qpos[:] = 0.0
    data.qvel[:] = 0.0
    data.qacc[:] = 0.0
    data.qpos[:7] = np.asarray(q, dtype=np.float64)
    if dq is not None:
        data.qvel[:7] = np.asarray(dq, dtype=np.float64)
    mujoco.mj_forward(model, data)
    if ddq is not None:
        data.qacc[:7] = np.asarray(ddq, dtype=np.float64)


def _joint_target(q, dq=None, ddq=None):
    return {
        "q": np.asarray(q, dtype=np.float64).copy(),
        "dq": np.zeros(7, dtype=np.float64)
        if dq is None
        else np.asarray(dq, dtype=np.float64).copy(),
        "ddq": np.zeros(7, dtype=np.float64)
        if ddq is None
        else np.asarray(ddq, dtype=np.float64).copy(),
    }


def _cartesian_target(q):
    return {
        "pose": forward_kinematics(np.asarray(q, dtype=np.float64)),
        "twist": np.zeros(6, dtype=np.float64),
        "acc": np.zeros(6, dtype=np.float64),
    }


def _make_controller(name):
    if name == "pd_g":
        return JointPDGravityController(Kp=JOINT_KP, Kd=JOINT_KD)
    if name == "ct":
        return ComputedTorqueController(Kp=JOINT_KP, Kd=JOINT_KD)
    if name == "cart_imp":
        return CartesianImpedanceController(Kp_cart=CART_KP, Kd_cart=CART_KD)
    raise ValueError(name)


def _target_for(name, q):
    if name == "cart_imp":
        return _cartesian_target(q)
    return _joint_target(q)


def _sample_joint_positions(model, n_samples, seed):
    rng = np.random.default_rng(seed)
    ranges = model.jnt_range[:7]
    span = ranges[:, 1] - ranges[:, 0]
    low = ranges[:, 0] + 0.05 * span
    high = ranges[:, 1] - 0.05 * span
    return rng.uniform(low, high, size=(n_samples, 7))


def test_compute_returns_7d_float64_finite_for_all_controllers():
    model, data = _make_hand_model_data()
    q = HOME_QPOS_ARM.copy()
    dq = np.zeros(7, dtype=np.float64)
    _reset_arm_state(model, data, q, dq)

    for name in ("pd_g", "ct", "cart_imp"):
        controller = _make_controller(name)
        tau = controller.compute(
            q,
            dq,
            _target_for(name, q),
            0.0,
            mj_model=model,
            mj_data=data,
        )

        assert tau.shape == (7,)
        assert tau.dtype == np.float64
        assert np.all(np.isfinite(tau))


def test_cartesian_impedance_accepts_partial_mujoco_context():
    model, _ = _make_hand_model_data()
    q = HOME_QPOS_ARM.copy()
    controller = _make_controller("cart_imp")

    tau = controller.compute(
        q,
        np.zeros(7, dtype=np.float64),
        _cartesian_target(q),
        0.0,
        mj_model=model,
        mj_data=None,
    )

    assert tau.shape == (7,)
    assert np.all(np.isfinite(tau))


def test_pd_gravity_returns_exact_gravity_at_zero_tracking_error():
    model, _ = _make_hand_model_data()
    controller = _make_controller("pd_g")
    q_samples = np.vstack(
        [HOME_QPOS_ARM, _sample_joint_positions(model, n_samples=5, seed=20260530)]
    )

    for q in q_samples:
        tau = controller.compute(
            q,
            np.zeros(7, dtype=np.float64),
            _joint_target(q),
            0.0,
        )

        np.testing.assert_allclose(tau, gravity(q), rtol=0.0, atol=1e-9)


def test_computed_torque_terms_rebuild_mujoco_rne():
    model, data = _make_hand_model_data()
    rng = np.random.default_rng(20260531)

    for q in _sample_joint_positions(model, n_samples=5, seed=20260531):
        dq = rng.uniform(-0.4, 0.4, size=7)
        ddq = rng.uniform(-1.0, 1.0, size=7)

        rebuilt = (
            mass_matrix(model, data, q, dq) @ ddq
            + coriolis_times_dq(model, data, q, dq)
            + gravity(q)
        )

        _reset_arm_state(model, data, q, dq, ddq)
        expected = np.zeros(model.nv, dtype=np.float64)
        mujoco.mj_rne(model, data, 1, expected)
        # mj_fullM includes joint armature, while mj_rne reports rigid-body
        # inverse dynamics without that explicit diagonal actuator inertia.
        # After removing that convention difference, this XML still shows
        # sub-mN*m CRB-vs-RNE numerical residuals, so use a 5e-4 absolute band.
        expected[:7] += model.dof_armature[:7] * ddq

        np.testing.assert_allclose(rebuilt, expected[:7], rtol=1e-8, atol=5e-4)


def test_controllers_hold_home_in_simulator_smoke():
    home_q = HOME_QPOS_ARM.copy()

    for name in ("pd_g", "ct", "cart_imp"):
        with Simulator(SCENE_XML, render=False, realtime=False) as sim:
            sim.reset_to_home()
            controller = _make_controller(name)
            target = _target_for(name, home_q)
            max_drift = 0.0

            for _ in range(int(np.ceil(1.0 / sim.dt))):
                q, dq = sim.get_joint_state()
                tau = controller.compute(
                    q,
                    dq,
                    target,
                    sim.get_time(),
                    mj_model=sim.mj_model,
                    mj_data=sim.mj_data,
                )
                assert np.all(np.isfinite(tau))

                sim.set_joint_torque(tau)
                sim.step()

                q_next, dq_next = sim.get_joint_state()
                assert np.all(np.isfinite(q_next))
                assert np.all(np.isfinite(dq_next))
                max_drift = max(max_drift, float(np.max(np.abs(q_next - home_q))))

            assert max_drift < 0.05
