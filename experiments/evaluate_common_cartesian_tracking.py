"""Evaluate three controllers on one flange Cartesian reference.

This script is intentionally separate from the M6 task pipelines.  It builds a
single MOVE + PLACE + HOLD flange reference, logs desired and actual flange states, and
exports paper-ready CSV/NPZ/PDF artifacts under results/paper/.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from experiments.run_stacking import CART_KD, CART_KP, JOINT_KD, JOINT_KP  # noqa: E402
from M2.ik import FRANKA_Q_MAX, FRANKA_Q_MIN, inverse_kinematics  # noqa: E402
from M3.trajectory import plan_cartesian_trajectory, plan_joint_trajectory  # noqa: E402
from M4.controllers import (  # noqa: E402
    CartesianImpedanceController,
    ComputedTorqueController,
    JointPDGravityController,
)
from M5 import scene  # noqa: E402
from M5.simulator import Simulator  # noqa: E402


SCENE_XML = PROJECT_ROOT / "assets" / "scene.xml"
PAPER_RESULTS_DIR = PROJECT_ROOT / "results" / "paper"

MOVE_DURATION = 1.5
PLACE_DURATION = 1.2
HOLD_DURATION = 0.8
SAFE_TRANSFER_Z = 0.19
DEFAULT_IK_SAMPLE_DT = 0.05
DEFAULT_SPEED_THRESHOLD_MM_S = 5.0
STAGE_MOVE = 0
STAGE_PLACE = 1
STAGE_HOLD = 2
STAGE_NAMES = {
    STAGE_MOVE: "MOVE",
    STAGE_PLACE: "PLACE",
    STAGE_HOLD: "HOLD",
}

TOP_DOWN_TCP_R = np.array(
    [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]],
    dtype=np.float64,
)

CONTROLLER_ORDER = ("pd_gravity", "computed_torque", "cartesian_impedance")
CONTROLLER_LABELS = {
    "pd_gravity": "PD+gravity",
    "computed_torque": "Computed torque",
    "cartesian_impedance": "Cartesian impedance",
}
CONTROLLER_LINESTYLES = {
    "pd_gravity": "-",
    "computed_torque": "--",
    "cartesian_impedance": "-.",
}
TABLE3_3_WINDOW_NOTE = (
    "position/orientation metrics: MOVE+PLACE; "
    "place_end_speed: HOLD end; "
    "convergence_time: PLACE+HOLD from PLACE start"
)


@dataclass(frozen=True)
class CommonReference:
    """MOVE + PLACE + HOLD Cartesian reference in flange/world semantics."""

    move_traj: object
    place_traj: object
    T_start: np.ndarray
    T_mid: np.ndarray
    T_end: np.ndarray
    move_duration: float
    place_duration: float
    hold_duration: float

    @property
    def duration(self) -> float:
        return self.move_duration + self.place_duration + self.hold_duration

    @property
    def place_start(self) -> float:
        return self.move_duration

    @property
    def hold_start(self) -> float:
        return self.move_duration + self.place_duration

    def target(self, t: float) -> dict:
        t = float(np.clip(t, 0.0, self.duration))
        if t < self.place_start:
            out = dict(self.move_traj(t))
            out["stage_index"] = np.asarray(float(STAGE_MOVE), dtype=np.float64)
            return out
        if t < self.hold_start:
            out = dict(self.place_traj(t - self.place_start))
            out["stage_index"] = np.asarray(float(STAGE_PLACE), dtype=np.float64)
            return out
        out = {
            "pose": self.T_end.copy(),
            "twist": np.zeros(6, dtype=np.float64),
            "acc": np.zeros(6, dtype=np.float64),
            "stage_index": np.asarray(float(STAGE_HOLD), dtype=np.float64),
        }
        return out


class JointReferenceWithHold:
    """Joint reference: B-spline tracking, then constant final IK solution."""

    def __init__(
        self,
        tracking_traj: object,
        q_hold: np.ndarray,
        tracking_duration: float,
        hold_duration: float,
    ) -> None:
        self.tracking_traj = tracking_traj
        self.q_hold = np.asarray(q_hold, dtype=np.float64).reshape(7)
        self.tracking_duration = float(tracking_duration)
        self.hold_duration = float(hold_duration)
        self.duration = self.tracking_duration + self.hold_duration

    def __call__(self, t: float) -> dict:
        t = float(np.clip(t, 0.0, self.duration))
        if t < self.tracking_duration:
            return self.tracking_traj(t)
        return {
            "q": self.q_hold.copy(),
            "dq": np.zeros(7, dtype=np.float64),
            "ddq": np.zeros(7, dtype=np.float64),
        }


class ExperimentLogger:
    """Small numeric logger with NPZ and flattened CSV export."""

    def __init__(self) -> None:
        self._records: list[dict[str, np.ndarray | float]] = []
        self._shapes: dict[str, tuple[int, ...]] = {}

    def log(self, **kwargs) -> None:
        record: dict[str, np.ndarray | float] = {}
        for key, value in kwargs.items():
            if key == "t":
                record[key] = float(value)
                shape: tuple[int, ...] = ()
            else:
                arr = np.asarray(value, dtype=np.float64).copy()
                record[key] = arr
                shape = arr.shape
            old_shape = self._shapes.setdefault(key, shape)
            if shape != old_shape:
                raise ValueError(f"log field {key!r} changed shape {old_shape} -> {shape}")
        self._records.append(record)

    def arrays(self) -> dict[str, np.ndarray]:
        if not self._records:
            return {}
        out: dict[str, np.ndarray] = {}
        for key in self._records[0]:
            values = [record[key] for record in self._records]
            out[key] = np.asarray(values, dtype=np.float64)
        return out

    def save_npz(self, path: Path, **metadata) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        data = self.arrays()
        for key, value in metadata.items():
            data[key] = np.asarray(value)
        np.savez_compressed(path, **data)

    def save_csv(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        arrays = self.arrays()
        if not arrays:
            return
        fieldnames: list[str] = []
        flattened: dict[str, np.ndarray] = {}
        n = len(next(iter(arrays.values())))
        for key, arr in arrays.items():
            arr = np.asarray(arr)
            if arr.ndim == 1:
                flattened[key] = arr
                fieldnames.append(key)
            else:
                flat = arr.reshape(n, -1)
                for idx in range(flat.shape[1]):
                    col = f"{key}_{idx}"
                    flattened[col] = flat[:, idx]
                    fieldnames.append(col)
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for row_idx in range(n):
                writer.writerow({name: flattened[name][row_idx] for name in fieldnames})


@dataclass
class ControllerRun:
    name: str
    metrics: dict[str, float | str]
    arrays: dict[str, np.ndarray]


def _invert_transform(T: np.ndarray) -> np.ndarray:
    T = np.asarray(T, dtype=np.float64)
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = T[:3, :3].T
    T_inv[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return T_inv


def _make_tcp_pose(pos: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = TOP_DOWN_TCP_R
    T[:3, 3] = np.asarray(pos, dtype=np.float64).reshape(3)
    return T


def _tcp_to_flange_pose(T_tcp: np.ndarray, T_flange_to_tcp: np.ndarray) -> np.ndarray:
    return np.asarray(T_tcp, dtype=np.float64) @ _invert_transform(T_flange_to_tcp)


def build_common_reference(
    T_flange_to_tcp: np.ndarray,
    *,
    move_duration: float = MOVE_DURATION,
    place_duration: float = PLACE_DURATION,
    hold_duration: float = HOLD_DURATION,
) -> CommonReference:
    """Build the paper reference from scene geometry and the safe transfer height."""
    start_tcp_pos = scene.BLOCK_INIT_POSITIONS[0].copy()
    start_tcp_pos[2] = SAFE_TRANSFER_Z

    target_center = scene.tower_block_center(0)
    mid_tcp_pos = target_center.copy()
    mid_tcp_pos[2] = SAFE_TRANSFER_Z

    start_tcp = _make_tcp_pose(start_tcp_pos)
    mid_tcp = _make_tcp_pose(mid_tcp_pos)
    end_tcp = _make_tcp_pose(target_center)

    T_start = _tcp_to_flange_pose(start_tcp, T_flange_to_tcp)
    T_mid = _tcp_to_flange_pose(mid_tcp, T_flange_to_tcp)
    T_end = _tcp_to_flange_pose(end_tcp, T_flange_to_tcp)

    return CommonReference(
        move_traj=plan_cartesian_trajectory(T_start, T_mid, move_duration, method="linear_slerp"),
        place_traj=plan_cartesian_trajectory(T_mid, T_end, place_duration, method="linear_slerp"),
        T_start=T_start,
        T_mid=T_mid,
        T_end=T_end,
        move_duration=float(move_duration),
        place_duration=float(place_duration),
        hold_duration=float(hold_duration),
    )


def controller_factory(name: str) -> Callable[[], object]:
    factories: dict[str, Callable[[], object]] = {
        "pd_gravity": lambda: JointPDGravityController(Kp=JOINT_KP, Kd=JOINT_KD),
        "computed_torque": lambda: ComputedTorqueController(Kp=JOINT_KP, Kd=JOINT_KD),
        "cartesian_impedance": lambda: CartesianImpedanceController(
            Kp_cart=CART_KP,
            Kd_cart=CART_KD,
        ),
    }
    if name not in factories:
        raise ValueError(f"unknown controller {name!r}")
    return factories[name]


def solve_ik_pose(target_pose: np.ndarray, q_seed: np.ndarray) -> tuple[np.ndarray, dict]:
    q, info = inverse_kinematics(
        target_pose,
        q_seed,
        method="dls",
        max_iter=800,
        tol_pos=5e-4,
        tol_rot=5e-3,
        damping=0.08,
        step_scale=0.45,
        joint_limits=(FRANKA_Q_MIN, FRANKA_Q_MAX),
    )
    return q.astype(np.float64, copy=False), info


def solve_reference_joint_trajectory(
    reference: CommonReference,
    q0: np.ndarray,
    sample_dt: float,
) -> tuple[object, np.ndarray, np.ndarray, list[dict]]:
    """Offline warm-start IK sampling for joint-space controllers."""
    tracking_duration = reference.hold_start
    raw_times = np.arange(0.0, tracking_duration + 0.5 * sample_dt, sample_dt)
    times = np.unique(np.concatenate([raw_times, [0.0, reference.place_start, tracking_duration]]))
    times = times[(times >= -1e-12) & (times <= tracking_duration + 1e-12)]
    times[0] = 0.0
    times[-1] = tracking_duration

    q_waypoints: list[np.ndarray] = []
    ik_infos: list[dict] = []
    q_work = np.asarray(q0, dtype=np.float64).reshape(7)
    for t in times:
        target = reference.target(float(t))
        q_work, info = solve_ik_pose(target["pose"], q_work)
        q_waypoints.append(q_work.copy())
        ik_infos.append(info)

    waypoints = np.asarray(q_waypoints, dtype=np.float64)
    tracking_trajectory = plan_joint_trajectory(
        waypoints[0],
        waypoints[-1],
        tracking_duration,
        method="bspline",
        waypoints=waypoints,
        waypoint_times=times,
    )
    trajectory = JointReferenceWithHold(
        tracking_trajectory,
        waypoints[-1],
        tracking_duration,
        reference.hold_duration,
    )
    return trajectory, times, waypoints, ik_infos


def set_arm_state(sim: Simulator, q: np.ndarray, dq: np.ndarray | None = None) -> None:
    """Set the seven arm joints directly; used only for the experiment initial state."""
    dq = np.zeros(7, dtype=np.float64) if dq is None else np.asarray(dq, dtype=np.float64)
    q = np.asarray(q, dtype=np.float64).reshape(7)
    for idx, name in enumerate(scene.ARM_JOINT_NAMES):
        joint_id = mujoco.mj_name2id(sim.mj_model, mujoco.mjtObj.mjOBJ_JOINT, name)
        qpos_addr = sim.mj_model.jnt_qposadr[joint_id]
        qvel_addr = sim.mj_model.jnt_dofadr[joint_id]
        sim.mj_data.qpos[qpos_addr] = q[idx]
        sim.mj_data.qvel[qvel_addr] = dq[idx]
    sim.mj_data.qacc[:] = 0.0
    sim.mj_data.qfrc_applied[:] = 0.0
    sim.mj_data.ctrl[:] = 0.0
    mujoco.mj_forward(sim.mj_model, sim.mj_data)


def flange_twist_world(sim: Simulator) -> np.ndarray:
    site_id = mujoco.mj_name2id(
        sim.mj_model,
        mujoco.mjtObj.mjOBJ_SITE,
        scene.FLANGE_SITE_NAME,
    )
    jacp = np.zeros((3, sim.mj_model.nv), dtype=np.float64)
    jacr = np.zeros((3, sim.mj_model.nv), dtype=np.float64)
    mujoco.mj_jacSite(sim.mj_model, sim.mj_data, jacp, jacr, site_id)
    return np.vstack([jacp, jacr]) @ sim.mj_data.qvel


def rotation_geodesic_angle(R_a: np.ndarray, R_b: np.ndarray) -> float:
    R_rel = np.asarray(R_a, dtype=np.float64).T @ np.asarray(R_b, dtype=np.float64)
    cos_theta = (float(np.trace(R_rel)) - 1.0) / 2.0
    return float(math.acos(np.clip(cos_theta, -1.0, 1.0)))


def compute_metrics(
    arrays: dict[str, np.ndarray],
    *,
    speed_threshold_mm_s: float,
) -> dict[str, float | str]:
    target_pose = arrays["target_pose"]
    actual_pose = arrays["actual_pose"]
    actual_twist = arrays["actual_twist"]
    stage_index = arrays["stage_index"].astype(int)
    t = arrays["t"]

    tracking_mask = stage_index != STAGE_HOLD
    if not np.any(tracking_mask):
        raise ValueError("tracking metrics require MOVE/PLACE samples")

    pos_err_m = np.linalg.norm(
        actual_pose[tracking_mask, :3, 3] - target_pose[tracking_mask, :3, 3],
        axis=1,
    )
    rot_err_rad = np.array(
        [
            rotation_geodesic_angle(target_pose[i, :3, :3], actual_pose[i, :3, :3])
            for i in np.flatnonzero(tracking_mask)
        ],
        dtype=np.float64,
    )
    speed_mm_s = np.linalg.norm(actual_twist[:, :3], axis=1) * 1000.0

    settle_mask = t >= t[stage_index == STAGE_PLACE][0] if np.any(stage_index == STAGE_PLACE) else np.zeros_like(t, dtype=bool)
    place_end_speed = float(speed_mm_s[-1])
    if np.any(settle_mask):
        place_t = t[settle_mask]
        place_speed = speed_mm_s[settle_mask]
        place_start = float(place_t[0])
        settle_time: float | str = "未收敛"
        for idx in range(len(place_t)):
            if np.all(place_speed[idx:] <= speed_threshold_mm_s):
                settle_time = float(place_t[idx] - place_start)
                break
    else:
        settle_time = "未收敛"

    return {
        "position_rmse_mm": float(np.sqrt(np.mean(pos_err_m**2)) * 1000.0),
        "max_position_error_mm": float(np.max(pos_err_m) * 1000.0),
        "orientation_rmse_deg": float(np.degrees(np.sqrt(np.mean(rot_err_rad**2)))),
        "place_end_speed_mm_s": place_end_speed,
        "place_speed_convergence_time_s": settle_time,
    }


def run_controller(
    name: str,
    *,
    out_dir: Path,
    render: bool,
    realtime: bool,
    ik_sample_dt: float,
    speed_threshold_mm_s: float,
) -> ControllerRun:
    with Simulator(SCENE_XML, render=render, realtime=realtime) as sim:
        sim.reset_to_home()
        sim.set_gripper_width(scene.GRIPPER_WIDTH_MAX)
        reference = build_common_reference(sim.get_T_flange_to_tcp())

        q0, q0_info = solve_ik_pose(reference.T_start, scene.HOME_QPOS_ARM)
        if not bool(q0_info.get("converged", False)):
            print(
                f"warning: initial IK for {name} not fully converged "
                f"(pos={q0_info.get('pos_err', math.nan):.3g}, "
                f"rot={q0_info.get('rot_err', math.nan):.3g})"
            )
        set_arm_state(sim, q0)

        joint_reference = None
        ik_times = np.empty((0,), dtype=np.float64)
        ik_waypoints = np.empty((0, 7), dtype=np.float64)
        if name != "cartesian_impedance":
            joint_reference, ik_times, ik_waypoints, ik_infos = solve_reference_joint_trajectory(
                reference,
                q0,
                sample_dt=ik_sample_dt,
            )
            unconverged = sum(not bool(info.get("converged", False)) for info in ik_infos)
            if unconverged:
                print(f"warning: {name} offline IK had {unconverged} unconverged waypoint(s)")

        controller = controller_factory(name)()
        logger = ExperimentLogger()
        n_steps = int(math.ceil(reference.duration / sim.dt))

        for step_idx in range(n_steps + 1):
            t_ref = min(step_idx * sim.dt, reference.duration)
            q, dq = sim.get_joint_state()
            cart_target = reference.target(t_ref)
            control_target = cart_target if name == "cartesian_impedance" else joint_reference(t_ref)
            tau = controller.compute(
                q,
                dq,
                control_target,
                t_ref,
                mj_model=sim.mj_model,
                mj_data=sim.mj_data,
            )
            actual_pose = sim.get_ee_pose()
            actual_twist = flange_twist_world(sim)
            stage_index = cart_target["stage_index"]

            logger.log(
                t=t_ref,
                stage_index=stage_index,
                target_pose=cart_target["pose"],
                target_twist=cart_target["twist"],
                target_acc=cart_target["acc"],
                q=q,
                dq=dq,
                tau=tau,
                actual_pose=actual_pose,
                actual_twist=actual_twist,
            )

            if step_idx < n_steps:
                sim.set_joint_torque(tau)
                sim.step()

        arrays = logger.arrays()
        metrics = compute_metrics(arrays, speed_threshold_mm_s=speed_threshold_mm_s)

        stem = f"common_reference_tracking_{name}"
        logger.save_npz(
            out_dir / f"{stem}.npz",
            dt=sim.dt,
            reference_endpoints=np.asarray([reference.T_start, reference.T_mid, reference.T_end]),
            waypoint_times=ik_times,
            waypoint_q=ik_waypoints,
            speed_threshold_mm_s=speed_threshold_mm_s,
            move_duration_s=reference.move_duration,
            place_duration_s=reference.place_duration,
            hold_duration_s=reference.hold_duration,
            metric_window_note=TABLE3_3_WINDOW_NOTE,
            joint_kp=JOINT_KP,
            joint_kd=JOINT_KD,
            cart_kp=CART_KP,
            cart_kd=CART_KD,
        )
        logger.save_csv(out_dir / f"{stem}.csv")

    return ControllerRun(name=name, metrics=metrics, arrays=arrays)


def write_table3_3(path: Path, runs: list[ControllerRun]) -> None:
    fieldnames = [
        "controller",
        "position_rmse_mm",
        "max_position_error_mm",
        "orientation_rmse_deg",
        "place_end_speed_mm_s",
        "place_speed_convergence_time_s",
        "stat_window_note",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for run in runs:
            row = {"controller": run.name}
            row.update(run.metrics)
            row["stat_window_note"] = TABLE3_3_WINDOW_NOTE
            writer.writerow(row)


def _format_metric(value: float | str, digits: int = 3) -> str:
    if isinstance(value, str):
        return value
    return f"{float(value):.{digits}f}"


def print_table3_3(runs: list[ControllerRun]) -> None:
    print("\nTable 3-3  Common Cartesian reference tracking")
    print(f"Windows: {TABLE3_3_WINDOW_NOTE}")
    print(
        "controller             pos_RMSE/mm  max_pos/mm  "
        "ori_RMSE/deg  place_end_speed/(mm/s)  conv_time/s"
    )
    for run in runs:
        m = run.metrics
        print(
            f"{run.name:<22} "
            f"{m['position_rmse_mm']:>11.3f} "
            f"{m['max_position_error_mm']:>11.3f} "
            f"{m['orientation_rmse_deg']:>13.3f} "
            f"{m['place_end_speed_mm_s']:>23.3f} "
            f"{_format_metric(m['place_speed_convergence_time_s']):>12}"
        )


def configure_matplotlib() -> None:
    plt.rcParams.update(
        {
            "font.sans-serif": ["Microsoft YaHei", "SimHei", "Arial Unicode MS", "DejaVu Sans"],
            "axes.unicode_minus": False,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        }
    )


def plot_tracking_error(
    path: Path,
    runs: list[ControllerRun],
    reference: CommonReference,
) -> None:
    configure_matplotlib()
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    for run in runs:
        arrays = run.arrays
        pos_err = np.linalg.norm(
            arrays["actual_pose"][:, :3, 3] - arrays["target_pose"][:, :3, 3],
            axis=1,
        ) * 1000.0
        ax.plot(
            arrays["t"],
            pos_err,
            linestyle=CONTROLLER_LINESTYLES[run.name],
            color="black",
            linewidth=1.4,
            label=CONTROLLER_LABELS[run.name],
        )
    ax.axhline(5.0, color="0.45", linestyle=(0, (1, 2)), linewidth=1.0)
    ax.axvline(reference.place_start, color="0.35", linestyle=":", linewidth=1.0)
    ax.axvline(reference.hold_start, color="0.35", linestyle=":", linewidth=1.0)
    ymax = ax.get_ylim()[1]
    ax.set_ylim(-0.12 * ymax, ymax)
    stage_label_y = -0.07 * ymax
    ax.text(reference.place_start, stage_label_y, "MOVE|PLACE", ha="center", va="center")
    ax.text(reference.hold_start, stage_label_y, "PLACE|HOLD", ha="center", va="center")
    ax.text(reference.duration, 5.0, "5 mm", ha="right", va="bottom", color="0.25")
    ax.set_xlabel("时间/s")
    ax.set_ylabel("位置误差/mm")
    ax.legend(frameon=False, loc="upper right")
    ax.grid(True, color="0.88", linewidth=0.6)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_place_velocity(
    path: Path,
    runs: list[ControllerRun],
    reference: CommonReference,
    *,
    speed_threshold_mm_s: float,
) -> None:
    configure_matplotlib()
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    for run in runs:
        arrays = run.arrays
        stage_index = arrays["stage_index"].astype(int)
        place_mask = stage_index >= STAGE_PLACE
        t_rel = arrays["t"][place_mask] - reference.place_start
        speed = np.linalg.norm(arrays["actual_twist"][place_mask, :3], axis=1) * 1000.0
        ax.plot(
            t_rel,
            np.maximum(speed, 1e-3),
            linestyle=CONTROLLER_LINESTYLES[run.name],
            color="black",
            linewidth=1.4,
            label=CONTROLLER_LABELS[run.name],
        )
    ax.set_yscale("log")
    ax.axhline(speed_threshold_mm_s, color="0.45", linestyle=(0, (1, 2)), linewidth=1.0)
    ax.text(
        reference.duration - reference.place_start,
        speed_threshold_mm_s,
        f"{speed_threshold_mm_s:g} mm/s",
        ha="right",
        va="bottom",
    )
    ax.axvline(reference.hold_start - reference.place_start, color="0.35", linestyle=":", linewidth=1.0)
    ax.text(
        reference.hold_start - reference.place_start,
        ax.get_ylim()[0] * 1.35,
        "PLACE|HOLD",
        ha="center",
        va="bottom",
    )
    ax.set_xlabel("时间/s")
    ax.set_ylabel("||v||/(mm·s^-1)")
    ax.legend(frameon=False, loc="upper right")
    ax.grid(True, color="0.88", linewidth=0.6)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def parse_controllers(value: str) -> list[str]:
    if value == "all":
        return list(CONTROLLER_ORDER)
    names = [part.strip() for part in value.split(",") if part.strip()]
    unknown = sorted(set(names) - set(CONTROLLER_ORDER))
    if unknown:
        raise ValueError(f"unknown controller(s): {unknown}")
    return names


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Evaluate three controllers on a common Cartesian flange reference.",
    )
    parser.add_argument("--controllers", default="all", help="Comma list or 'all'.")
    parser.add_argument("--out", type=Path, default=PAPER_RESULTS_DIR, help="Output directory.")
    parser.add_argument("--render", action="store_true", help="Open the MuJoCo viewer.")
    parser.add_argument("--realtime", action="store_true", help="Throttle viewer to wall time.")
    parser.add_argument("--ik-sample-dt", type=float, default=DEFAULT_IK_SAMPLE_DT)
    parser.add_argument(
        "--speed-threshold-mm-s",
        type=float,
        default=DEFAULT_SPEED_THRESHOLD_MM_S,
        help="Threshold for place-stage velocity convergence.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    out_dir = args.out
    out_dir.mkdir(parents=True, exist_ok=True)
    controller_names = parse_controllers(args.controllers)

    runs = [
        run_controller(
            name,
            out_dir=out_dir,
            render=args.render,
            realtime=args.realtime,
            ik_sample_dt=args.ik_sample_dt,
            speed_threshold_mm_s=args.speed_threshold_mm_s,
        )
        for name in controller_names
    ]

    # Rebuild a reference only for plotting the stage boundary; endpoints match runtime XML.
    reference = build_common_reference(scene.T_FLANGE_TO_TCP_STATIC)
    write_table3_3(out_dir / "table3_3_common_cartesian_tracking.csv", runs)
    plot_tracking_error(out_dir / "fig3_4_tracking_error.pdf", runs, reference)
    plot_place_velocity(
        out_dir / "fig3_5_place_velocity_convergence.pdf",
        runs,
        reference,
        speed_threshold_mm_s=args.speed_threshold_mm_s,
    )
    print_table3_3(runs)
    print(f"\nWrote paper artifacts to {out_dir}")


if __name__ == "__main__":
    main()
