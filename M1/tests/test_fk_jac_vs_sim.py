import sys
from pathlib import Path

import mujoco
import numpy as np

M1_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = M1_DIR.parent
for path in (M1_DIR, REPO_ROOT):
    path_str = str(path)
    if path_str not in sys.path:
        sys.path.insert(0, path_str)

from kinematics import forward_kinematics, jacobian
from M5 import scene
from M5.simulator import Simulator


SCENE_XML = REPO_ROOT / "assets" / "scene.xml"
N_SAMPLES = 100
SEED = 42
TOL = 1e-6


def _named_ids(model, obj_type, names):
    ids = [
        mujoco.mj_name2id(model, obj_type, name)
        for name in names
    ]
    missing = [name for name, obj_id in zip(names, ids) if obj_id < 0]
    if missing:
        raise RuntimeError(f"Missing MuJoCo objects: {missing}")
    return np.array(ids, dtype=np.int64)


def _rotation_geodesic_angle(R_a, R_b):
    R_err = R_a.T @ R_b
    cos_angle = (np.trace(R_err) - 1.0) / 2.0
    return float(np.arccos(np.clip(cos_angle, -1.0, 1.0)))


def run_fk_jac_vs_sim(n_samples=N_SAMPLES, seed=SEED):
    rng = np.random.default_rng(seed)
    max_pos_err = 0.0
    max_rot_err = 0.0
    max_jac_err = 0.0

    with Simulator(SCENE_XML, render=False, realtime=False) as sim:
        model = sim.mj_model
        data = sim.mj_data

        arm_joint_ids = _named_ids(
            model,
            mujoco.mjtObj.mjOBJ_JOINT,
            scene.ARM_JOINT_NAMES,
        )
        qpos_addr = np.array(
            [model.jnt_qposadr[joint_id] for joint_id in arm_joint_ids],
            dtype=np.int64,
        )
        dof_addr = np.array(
            [model.jnt_dofadr[joint_id] for joint_id in arm_joint_ids],
            dtype=np.int64,
        )
        joint_limits = model.jnt_range[arm_joint_ids].copy()

        flange_site_id = mujoco.mj_name2id(
            model,
            mujoco.mjtObj.mjOBJ_SITE,
            scene.FLANGE_SITE_NAME,
        )
        if flange_site_id < 0:
            raise RuntimeError(f"Missing MuJoCo site: {scene.FLANGE_SITE_NAME}")

        jacp = np.zeros((3, model.nv), dtype=np.float64)
        jacr = np.zeros((3, model.nv), dtype=np.float64)

        for _ in range(n_samples):
            q = rng.uniform(joint_limits[:, 0], joint_limits[:, 1])

            data.qpos[qpos_addr] = q
            data.qvel[dof_addr] = 0.0
            mujoco.mj_forward(model, data)

            T_fk = forward_kinematics(q)
            T_sim = sim.get_ee_pose()

            pos_err = np.linalg.norm(T_fk[:3, 3] - T_sim[:3, 3])
            rot_err = _rotation_geodesic_angle(T_fk[:3, :3], T_sim[:3, :3])

            J_fk = jacobian(q)
            mujoco.mj_jacSite(model, data, jacp, jacr, flange_site_id)
            J_mj = np.vstack((jacp[:, dof_addr], jacr[:, dof_addr]))
            jac_err = np.max(np.abs(J_fk - J_mj))

            max_pos_err = max(max_pos_err, float(pos_err))
            max_rot_err = max(max_rot_err, float(rot_err))
            max_jac_err = max(max_jac_err, float(jac_err))

    return {
        "fk_position_max": max_pos_err,
        "fk_rotation_max": max_rot_err,
        "jacobian_max": max_jac_err,
    }


def print_summary(summary):
    print("M1 FK/Jacobian vs M5 Simulator/MuJoCo")
    print(f"  FK position max error: {summary['fk_position_max']:.3e}")
    print(f"  FK rotation max error: {summary['fk_rotation_max']:.3e}")
    print(f"  Jacobian max error:    {summary['jacobian_max']:.3e}")


def assert_summary(summary):
    assert summary["fk_position_max"] < TOL
    assert summary["fk_rotation_max"] < TOL
    assert summary["jacobian_max"] < TOL


def test_fk_jac_vs_sim():
    summary = run_fk_jac_vs_sim()
    print_summary(summary)
    assert_summary(summary)


if __name__ == "__main__":
    result = run_fk_jac_vs_sim()
    print_summary(result)
    assert_summary(result)
