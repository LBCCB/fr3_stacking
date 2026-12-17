import argparse
import sys
import time
from pathlib import Path

import mujoco
import numpy as np


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from M1.kinematics import forward_kinematics
from M4.controllers import (
    CartesianImpedanceController,
    ComputedTorqueController,
    JointPDGravityController,
)


Q_HOME = np.array([0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853])
TORQUE_LIMITS = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])


def make_controller(name):
    if name == "pd_g":
        return JointPDGravityController(
            Kp=np.array([80, 80, 60, 60, 30, 20, 10.0]),
            Kd=np.array([12, 12, 10, 10, 6, 4, 2.0]),
        )
    if name == "ct":
        return ComputedTorqueController(
            Kp=np.array([80, 80, 60, 60, 30, 20, 10.0]),
            Kd=np.array([12, 12, 10, 10, 6, 4, 2.0]),
        )
    if name == "cart_imp":
        return CartesianImpedanceController(
            Kp_cart=np.array([250, 250, 250, 20, 20, 20.0]),
            Kd_cart=np.array([35, 35, 35, 6, 6, 6.0]),
        )
    raise ValueError(f"unknown controller: {name}")


def make_target(name):
    if name == "cart_imp":
        return {
            "pose": forward_kinematics(Q_HOME),
            "twist": np.zeros(6),
            "acc": np.zeros(6),
        }
    return {
        "q": Q_HOME.copy(),
        "dq": np.zeros(7),
        "ddq": np.zeros(7),
    }


def load_model():
    model = mujoco.MjModel.from_xml_path(
        str(PROJECT_ROOT / "assets" / "fr3_with_hand.xml")
    )
    # verify_mujoco writes qfrc_applied directly, so disable XML actuators and
    # keep the controller torque as the only source during verification.
    model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)
    return model


def apply_controller(model, data, controller, target, t):
    q = data.qpos[:7].copy()
    dq = data.qvel[:7].copy()
    tau = controller.compute(q, dq, target, t, model, data)
    data.qfrc_applied[:] = 0.0
    data.qfrc_applied[:7] = np.clip(tau, -TORQUE_LIMITS, TORQUE_LIMITS)
    return tau


def run_numeric(controller_name, duration):
    model = load_model()
    data = mujoco.MjData(model)
    controller = make_controller(controller_name)
    target = make_target(controller_name)

    mujoco.mj_resetData(model, data)
    data.qpos[:7] = Q_HOME
    data.qvel[:7] = 0.0
    mujoco.mj_forward(model, data)

    steps = int(duration / model.opt.timestep)
    max_tau = 0.0
    max_qerr = 0.0

    for k in range(steps):
        tau = apply_controller(model, data, controller, target, k * model.opt.timestep)
        max_tau = max(max_tau, float(np.max(np.abs(tau))))
        mujoco.mj_step(model, data)
        max_qerr = max(max_qerr, float(np.linalg.norm(data.qpos[:7] - Q_HOME)))

    print(
        f"{controller_name}: finite={np.all(np.isfinite(data.qpos[:7]))} "
        f"max_tau={max_tau:.3f} max_qerr={max_qerr:.3e}"
    )


def run_viewer(controller_name, duration):
    import mujoco.viewer

    model = load_model()
    data = mujoco.MjData(model)
    controller = make_controller(controller_name)
    target = make_target(controller_name)

    mujoco.mj_resetData(model, data)
    data.qpos[:7] = Q_HOME
    data.qvel[:7] = 0.0
    mujoco.mj_forward(model, data)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start = time.time()
        while viewer.is_running() and time.time() - start < duration:
            step_start = time.time()
            apply_controller(model, data, controller, target, data.time)
            mujoco.mj_step(model, data)
            viewer.sync()
            sleep_time = model.opt.timestep - (time.time() - step_start)
            if sleep_time > 0:
                time.sleep(sleep_time)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--controller",
        choices=["pd_g", "ct", "cart_imp", "all"],
        default="all",
    )
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--viewer", action="store_true")
    args = parser.parse_args()

    if args.viewer:
        name = "ct" if args.controller == "all" else args.controller
        run_viewer(name, args.duration)
        return

    names = ["pd_g", "ct", "cart_imp"] if args.controller == "all" else [args.controller]
    for name in names:
        run_numeric(name, args.duration)


if __name__ == "__main__":
    main()
