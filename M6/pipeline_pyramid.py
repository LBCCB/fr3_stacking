"""M6 task integration — three-block pyramid benchmark.

This variant keeps the baseline weld-based pick/place flow but changes the
target layout to a lower-two / upper-one pyramid:
  - block_1: lower left
  - block_2: lower right
  - block_3: upper center

The baseline `M6.pipeline` module is intentionally left unchanged.
"""
from __future__ import annotations

import math
import warnings
from dataclasses import dataclass
from typing import TYPE_CHECKING

import mujoco
import numpy as np

from M1.kinematics import forward_kinematics
from M2.ik import FRANKA_Q_MAX, FRANKA_Q_MIN, inverse_kinematics
from M3.trajectory import concatenate, plan_cartesian_trajectory, plan_joint_trajectory
from M4.controllers import CartesianImpedanceController, Controller
from M5 import scene
from M5.logger import Logger
from M5.utils import mat_to_quat_wxyz

if TYPE_CHECKING:
    from M5.simulator import Simulator


# =========================================================================
# TaskConfig
# =========================================================================

@dataclass(frozen=True)
class TaskConfig:
    """Internal timing, geometry, and evaluation constants."""

    safe_transfer_z: float = 0.19
    retreat_z: float = 0.50          # retreat altitude before horizontal move (m)
    retreat_xy: tuple[float, float] = (0.35, -0.25)

    grasp_width: float = 0.045
    open_width: float = scene.GRIPPER_WIDTH_MAX

    approach_duration: float = 1.5
    descend_duration: float = 1.2
    grasp_hold_duration: float = 1.0
    lift_duration: float = 1.2
    move_duration: float = 1.5
    place_approach_duration: float = 1.0   # descend to 1cm above target
    place_final_duration: float = 1.2       # slow final descent to target
    place_settle_duration: float = 1.2      # hold at target before release
    release_hold_duration: float = 0.8
    retreat_up_duration: float = 1.2
    retreat_away_duration: float = 1.2
    settle_duration: float = 3.0

    ik_max_iter: int = 800
    ik_tol_pos: float = 5e-4
    ik_tol_rot: float = 5e-3
    ik_damping: float = 0.08
    ik_step_scale: float = 0.45

    xy_threshold_m: float = 0.005
    z_threshold_m: float = 0.005
    tilt_threshold_rad: float = math.radians(10.0)


DEFAULT_CONFIG = TaskConfig()

_LOG_FIELDS = [
    "q", "dq", "tau", "ee_pose", "tcp_pose",
    "block_poses", "gripper_width", "stage_index",
]

# TCP target orientation — top-down grasp (local +z = world -z)
_TCP_TOP_GRASP_R = np.array(
    [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]],
    dtype=np.float64,
)

# Bottom-block center offset from the pyramid centerline.  The offset is along
# world x so the gripper's y-opening direction has clearance between blocks.
PYRAMID_BASE_HALF_SPACING: float = 0.030


def pyramid_block_center(k: int) -> np.ndarray:
    """Target center for block k in the pyramid layout."""
    if k < 0 or k >= scene.N_BLOCKS:
        raise ValueError(f"block index must be in [0, {scene.N_BLOCKS}), got {k}")

    x_offsets = (
        -PYRAMID_BASE_HALF_SPACING,
        PYRAMID_BASE_HALF_SPACING,
        0.0,
    )
    z_centers = (
        scene.TOWER_BASE_Z + 0.5 * scene.BLOCK_SIZE,
        scene.TOWER_BASE_Z + 0.5 * scene.BLOCK_SIZE,
        scene.TOWER_BASE_Z + 1.5 * scene.BLOCK_SIZE,
    )
    return np.array([
        scene.TOWER_BASE_XY[0] + x_offsets[k],
        scene.TOWER_BASE_XY[1],
        z_centers[k],
    ], dtype=np.float64)


# =========================================================================
# helpers
# =========================================================================

def _invert_transform(T: np.ndarray) -> np.ndarray:
    T = np.asarray(T, dtype=np.float64)
    if T.shape != (4, 4):
        raise ValueError(f"T must have shape (4, 4), got {T.shape}")
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = T[:3, :3].T
    T_inv[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return T_inv


def _make_tcp_pose(pos: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = _TCP_TOP_GRASP_R
    T[:3, 3] = np.asarray(pos, dtype=np.float64).reshape(3)
    return T


def _tcp_to_flange_pose(T_tcp: np.ndarray, T_flange_to_tcp: np.ndarray) -> np.ndarray:
    return np.asarray(T_tcp, dtype=np.float64) @ _invert_transform(T_flange_to_tcp)


def _solve_ik(T_flange: np.ndarray, q_seed: np.ndarray, config: TaskConfig):
    q_sol, info = inverse_kinematics(
        T_flange, q_seed, method="dls",
        max_iter=config.ik_max_iter,
        tol_pos=config.ik_tol_pos, tol_rot=config.ik_tol_rot,
        damping=config.ik_damping, step_scale=config.ik_step_scale,
        joint_limits=(FRANKA_Q_MIN, FRANKA_Q_MAX),
    )
    return q_sol.astype(np.float64, copy=False), info


def _minimum_duration(sim: "Simulator", duration: float) -> float:
    return max(float(duration), float(sim.dt))


# =========================================================================
# Block attachment (runtime MuJoCo weld equality)
# =========================================================================

_HAND_BLOCK_WELD_NAMES = tuple(
    f"hand_block_{i + 1}_weld" for i in range(scene.N_BLOCKS)
)


class _BlockAttachment:
    """Runtime hand→block MuJoCo weld.

    At grasp time we write the current block-in-hand relative pose into the
    precompiled weld's eq_data and then enable the corresponding eq_active bit.
    """
    __slots__ = ("eq_id",)

    def __init__(self, sim: "Simulator", block_index: int, hand_id: int):
        weld_name = _HAND_BLOCK_WELD_NAMES[block_index]
        eq_id = mujoco.mj_name2id(
            sim.mj_model, mujoco.mjtObj.mjOBJ_EQUALITY, weld_name,
        )
        if eq_id < 0:
            raise RuntimeError(
                f"Missing equality weld {weld_name!r}; check assets/scene.xml"
            )
        if sim.mj_model.eq_type[eq_id] != mujoco.mjtEq.mjEQ_WELD:
            raise RuntimeError(f"Equality {weld_name!r} is not a weld")
        if sim.mj_model.eq_obj1id[eq_id] != hand_id:
            raise RuntimeError(f"Equality {weld_name!r} does not use hand as body1")

        block_body_id = mujoco.mj_name2id(
            sim.mj_model,
            mujoco.mjtObj.mjOBJ_BODY,
            scene.BLOCK_NAMES[block_index],
        )
        if block_body_id < 0:
            raise RuntimeError(f"Missing block body {scene.BLOCK_NAMES[block_index]!r}")
        if sim.mj_model.eq_obj2id[eq_id] != block_body_id:
            raise RuntimeError(
                f"Equality {weld_name!r} does not target "
                f"{scene.BLOCK_NAMES[block_index]!r} as body2"
            )

        hpos = sim.mj_data.xpos[hand_id].copy()
        hmat = sim.mj_data.xmat[hand_id].reshape(3, 3).copy()
        bpos = sim.mj_data.xpos[block_body_id].copy()
        bmat = sim.mj_data.xmat[block_body_id].reshape(3, 3).copy()

        R_hand_world = hmat.T
        rel_pos = R_hand_world @ (bpos - hpos)
        rel_quat = mat_to_quat_wxyz(R_hand_world @ bmat)

        # For weld constraints eq_data is:
        # [anchor(3), relpos(3), relquat_wxyz(4), torquescale(1)].
        sim.mj_model.eq_data[eq_id, 0:3] = 0.0
        sim.mj_model.eq_data[eq_id, 3:6] = rel_pos
        sim.mj_model.eq_data[eq_id, 6:10] = rel_quat
        sim.mj_data.eq_active[eq_id] = 1
        mujoco.mj_forward(sim.mj_model, sim.mj_data)
        self.eq_id = eq_id

    def release(self, sim: "Simulator") -> None:
        sim.mj_data.eq_active[self.eq_id] = 0
        mujoco.mj_forward(sim.mj_model, sim.mj_data)


def _deactivate_block_welds(sim: "Simulator") -> None:
    for weld_name in _HAND_BLOCK_WELD_NAMES:
        eq_id = mujoco.mj_name2id(
            sim.mj_model, mujoco.mjtObj.mjOBJ_EQUALITY, weld_name,
        )
        if eq_id < 0:
            raise RuntimeError(
                f"Missing equality weld {weld_name!r}; check assets/scene.xml"
            )
        sim.mj_data.eq_active[eq_id] = 0
    mujoco.mj_forward(sim.mj_model, sim.mj_data)


# =========================================================================
# trajectory execution
# =========================================================================

def _track_trajectory(
    sim: "Simulator",
    controller: Controller,
    trajectory,
    logger: Logger,
    *,
    gripper_width: float,
    stage_index: int,
) -> None:
    n_steps = max(1, int(math.ceil(float(trajectory.duration) / sim.dt)))
    for i in range(n_steps):
        if not sim.is_viewer_running():
            break

        q, dq = sim.get_joint_state()
        target = trajectory(min(i * sim.dt, trajectory.duration))
        tau = controller.compute(
            q, dq, target, sim.get_time(),
            mj_model=sim.mj_model, mj_data=sim.mj_data,
        )

        sim.set_gripper_width(gripper_width)
        sim.set_joint_torque(tau)
        logger.log(
            t=sim.get_time(), q=q, dq=dq, tau=tau,
            ee_pose=forward_kinematics(q), tcp_pose=sim.get_tcp_pose(),
            block_poses=sim.get_block_poses(),
            gripper_width=np.asarray(sim.get_gripper_width(), dtype=np.float64),
            stage_index=np.asarray(float(stage_index), dtype=np.float64),
        )
        sim.step()


def _make_phase_trajectory(
    sim: "Simulator",
    controller: Controller,
    flange_targets: list[np.ndarray],
    durations: list[float],
    q_seed: np.ndarray,
    config: TaskConfig,
):
    q_targets: list[np.ndarray] = []
    ik_infos: list[dict] = []
    q_work = np.asarray(q_seed, dtype=np.float64).reshape(7)

    for T_flange in flange_targets:
        q_work, info = _solve_ik(T_flange, q_work, config)
        q_targets.append(q_work.copy())
        ik_infos.append(info)

    if isinstance(controller, CartesianImpedanceController):
        segments = []
        q_start, _ = sim.get_joint_state()
        start_pose = forward_kinematics(q_start)
        for T_target, duration in zip(flange_targets, durations):
            duration = _minimum_duration(sim, duration)
            segments.append(plan_cartesian_trajectory(start_pose, T_target, duration))
            start_pose = T_target
    else:
        segments = []
        q_start, _ = sim.get_joint_state()
        for q_target, duration in zip(q_targets, durations):
            duration = _minimum_duration(sim, duration)
            segments.append(plan_joint_trajectory(q_start, q_target, duration, method="quintic"))
            q_start = q_target

    trajectory = segments[0] if len(segments) == 1 else concatenate(segments)
    return trajectory, q_work, ik_infos


def _execute_tcp_move(
    sim: "Simulator",
    controller: Controller,
    logger: Logger,
    *,
    tcp_targets: list[np.ndarray],
    durations: list[float],
    gripper_width: float,
    stage_index: int,
    q_seed: np.ndarray,
    config: TaskConfig,
    T_flange_to_tcp: np.ndarray,
    ik_failures: list[dict[str, object]] | None = None,
) -> np.ndarray:
    if len(tcp_targets) != len(durations):
        raise ValueError("tcp_targets and durations must have the same length")

    flange_targets = [
        _tcp_to_flange_pose(T_tcp, T_flange_to_tcp) for T_tcp in tcp_targets
    ]
    trajectory, q_seed_next, ik_infos = _make_phase_trajectory(
        sim, controller, flange_targets, durations, q_seed, config,
    )
    for target_ordinal, info in enumerate(ik_infos, start=1):
        if bool(info.get("converged", False)):
            continue
        failure = {
            "stage_index": int(stage_index),
            "target_ordinal": int(target_ordinal),
            "pos_err": float(info.get("pos_err", math.nan)),
            "rot_err": float(info.get("rot_err", math.nan)),
        }
        if "iters" in info:
            failure["iters"] = int(info["iters"])
        if ik_failures is not None:
            ik_failures.append(failure)
        warnings.warn(
            f"IK did not converge: stage={stage_index}, "
            f"pos_err={failure['pos_err']:.6g}, rot_err={failure['rot_err']:.6g}",
            RuntimeWarning, stacklevel=2,
        )

    _track_trajectory(
        sim, controller, trajectory, logger,
        gripper_width=gripper_width, stage_index=stage_index,
    )
    return q_seed_next


def _placement_refinement(
    sim: "Simulator",
    controller: Controller,
    logger: Logger,
    *,
    place_tcp: np.ndarray,
    gripper_width: float,
    stage_index: int,
    q_seed: np.ndarray,
    config: TaskConfig,
    T_flange_to_tcp: np.ndarray,
    max_iterations: int = 3,
    pos_tol_m: float = 0.001,  # 1mm
) -> np.ndarray:
    """Closed-loop IK refinement for non-Cartesian controllers.

    Joint-space controllers track q_exact precisely but M1 FK may differ
    from MuJoCo's true forward kinematics.  This function repeatedly:
      1. reads the *actual* flange pose from the simulator
      2. runs IK to the desired flange pose
      3. moves to the refined q target

    so the end-effector converges to the true desired TCP position.
    """
    T_flange_desired = _tcp_to_flange_pose(place_tcp, T_flange_to_tcp)

    for iteration in range(max_iterations):
        q_actual, _ = sim.get_joint_state()
        T_actual = forward_kinematics(q_actual)
        pos_err = float(np.linalg.norm(T_actual[:3, 3] - T_flange_desired[:3, 3]))
        if pos_err < pos_tol_m:
            break

        q_refined, _ = _solve_ik(T_flange_desired, q_actual, config)

        # Short joint move to refined target
        dur = _minimum_duration(sim, max(0.4, pos_err * 15))  # scale with error
        traj = plan_joint_trajectory(q_actual, q_refined, dur, method="quintic")
        _track_trajectory(
            sim, controller, traj, logger,
            gripper_width=gripper_width, stage_index=stage_index,
        )
        q_seed = q_refined

    return q_seed


# =========================================================================
# evaluation
# =========================================================================

def _block_tilt_angle(T_block: np.ndarray) -> float:
    z_axis = np.asarray(T_block[:3, 2], dtype=np.float64)
    norm = float(np.linalg.norm(z_axis))
    if norm < 1e-12:
        return math.pi
    cos_tilt = float(np.clip(abs(z_axis[2]) / norm, -1.0, 1.0))
    return float(math.acos(cos_tilt))


def _pyramid_error_arrays(block_poses: np.ndarray):
    xy_errors, z_errors, tilt_angles = [], [], []
    for k in range(scene.N_BLOCKS):
        actual_pos = block_poses[k, :3, 3]
        target_pos = pyramid_block_center(k)
        xy_errors.append(float(np.linalg.norm(actual_pos[:2] - target_pos[:2])))
        z_errors.append(float(abs(actual_pos[2] - target_pos[2])))
        tilt_angles.append(_block_tilt_angle(block_poses[k]))
    return (
        np.asarray(xy_errors, dtype=np.float64),
        np.asarray(z_errors, dtype=np.float64),
        np.asarray(tilt_angles, dtype=np.float64),
    )


def _poses_within_pyramid_thresholds(block_poses: np.ndarray, config: TaskConfig) -> bool:
    xy, z, tilt = _pyramid_error_arrays(block_poses)
    return bool(np.all(xy < config.xy_threshold_m)
                and np.all(z < config.z_threshold_m)
                and np.all(tilt < config.tilt_threshold_rad))


def _stable_during_settle(logger: Logger, settle_start: float, config: TaskConfig) -> bool:
    t_log = logger.get_array("t")
    block_pose_log = logger.get_array("block_poses")
    if t_log.size == 0 or block_pose_log.size == 0:
        return False
    mask = t_log >= float(settle_start)
    if not np.any(mask):
        return False
    st = t_log[mask]
    sp = block_pose_log[mask]
    for off in (1.0, 2.0, 3.0):
        idx = int(np.argmin(np.abs(st - (float(settle_start) + off))))
        if not _poses_within_pyramid_thresholds(sp[idx], config):
            return False
    return True


def _evaluate_pyramid(sim, logger, settle_start, config):
    block_poses = sim.get_block_poses()
    xy, z, tilt = _pyramid_error_arrays(block_poses)
    return {
        "pyramid_offset_mm": float(np.max(xy) * 1000.0),
        "stable_3s": _stable_during_settle(logger, settle_start, config),
        "xy_errors_m": xy, "z_errors_m": z, "tilt_angles_rad": tilt,
    }


# =========================================================================
# main pipeline
# =========================================================================

def run_pyramid_task(
    sim: "Simulator",
    controller: Controller,
    randomize: bool = False,
) -> dict:
    """Run the complete three-block pyramid stacking task.

    The block-attachment weld equality is active during LIFT/MOVE/PLACE
    phases so carried blocks are coupled into the MuJoCo dynamics.
    """
    if randomize:
        warnings.warn(
            "run_pyramid_task(randomize=True) does not reset the scene; "
            "call sim.reset(...) before run_pyramid_task().",
            RuntimeWarning, stacklevel=2,
        )

    config = DEFAULT_CONFIG
    logger = Logger(dt=sim.dt, fields=_LOG_FIELDS)
    task_start_time = sim.get_time()
    ik_failures: list[dict[str, object]] = []

    sim.set_gripper_width(config.open_width)
    T_flange_to_tcp = sim.get_T_flange_to_tcp()
    hand_id = mujoco.mj_name2id(sim.mj_model, mujoco.mjtObj.mjOBJ_BODY, "hand")
    if hand_id < 0:
        raise RuntimeError("Missing body 'hand' in MuJoCo model")
    _deactivate_block_welds(sim)

    q_seed = scene.HOME_QPOS_ARM.copy()
    # Retreat: high altitude, well clear of everything
    retreat_tcp = _make_tcp_pose(np.array(
        [config.retreat_xy[0], config.retreat_xy[1], config.retreat_z],
        dtype=np.float64,
    ))

    stage_index = 0
    for k in range(scene.N_BLOCKS):
        block_center = sim.get_block_pose(k)[:3, 3].copy()
        target_center = pyramid_block_center(k)

        pickup_high = block_center.copy()
        pickup_high[2] = config.safe_transfer_z
        place_high = target_center.copy()
        place_high[2] = config.safe_transfer_z
        # Two-step placement: approach (1cm above) -> final
        place_approach = target_center.copy()
        place_approach[2] += 0.01

        grasp_tcp = _make_tcp_pose(block_center)
        pickup_high_tcp = _make_tcp_pose(pickup_high)
        place_tcp = _make_tcp_pose(target_center)
        place_high_tcp = _make_tcp_pose(place_high)
        place_approach_tcp = _make_tcp_pose(place_approach)
        # Straight-up retreat waypoint
        retreat_up_pos = target_center.copy()
        retreat_up_pos[2] = config.retreat_z
        retreat_up_tcp = _make_tcp_pose(retreat_up_pos)

        # --- APPROACH -----------------------------------------------
        stage_index += 1
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[pickup_high_tcp],
            durations=[config.approach_duration],
            gripper_width=config.open_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )

        # --- GRASP --------------------------------------------------
        stage_index += 1
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[grasp_tcp],
            durations=[config.descend_duration],
            gripper_width=config.open_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[grasp_tcp],
            durations=[config.grasp_hold_duration],
            gripper_width=config.grasp_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )

        # ==================== WELD ATTACH ============================
        weld = _BlockAttachment(sim, k, hand_id)
        print(f"  [weld] block_{k+1} attached to hand")
        # =============================================================

        # --- LIFT ---------------------------------------------------
        stage_index += 1
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[pickup_high_tcp],
            durations=[config.lift_duration],
            gripper_width=config.grasp_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )

        # --- MOVE above pyramid target ------------------------------
        stage_index += 1
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[place_high_tcp],
            durations=[config.move_duration],
            gripper_width=config.grasp_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )

        # --- PLACE: approach (fast) -> final (slow) -> settle --------
        stage_index += 1
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[place_approach_tcp],
            durations=[config.place_approach_duration],
            gripper_width=config.grasp_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[place_tcp],
            durations=[config.place_final_duration],
            gripper_width=config.grasp_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[place_tcp],
            durations=[config.place_settle_duration],
            gripper_width=config.grasp_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )
        # Closed-loop refinement for joint-space controllers
        if not isinstance(controller, CartesianImpedanceController):
            q_seed = _placement_refinement(
                sim, controller, logger,
                place_tcp=place_tcp,
                gripper_width=config.grasp_width,
                stage_index=stage_index, q_seed=q_seed, config=config,
                T_flange_to_tcp=T_flange_to_tcp,
            )

        # ==================== WELD RELEASE ===========================
        weld.release(sim)
        print(f"  [weld] block_{k+1} released")
        weld = None
        # =============================================================

        # --- RELEASE ------------------------------------------------
        stage_index += 1
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[place_tcp],
            durations=[config.release_hold_duration],
            gripper_width=config.open_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )

        # --- RETREAT: straight up -> away ---------------------------
        stage_index += 1
        q_seed = _execute_tcp_move(
            sim, controller, logger,
            tcp_targets=[retreat_up_tcp, retreat_tcp],
            durations=[config.retreat_up_duration, config.retreat_away_duration],
            gripper_width=config.open_width,
            stage_index=stage_index, q_seed=q_seed, config=config,
            T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
        )

    # --- SETTLE --------------------------------------------------------
    settle_start = sim.get_time()
    stage_index += 1
    q_seed = _execute_tcp_move(
        sim, controller, logger,
        tcp_targets=[retreat_tcp],
        durations=[config.settle_duration],
        gripper_width=config.open_width,
        stage_index=stage_index, q_seed=q_seed, config=config,
        T_flange_to_tcp=T_flange_to_tcp, ik_failures=ik_failures,
    )

    _ = q_seed
    metrics = _evaluate_pyramid(sim, logger, settle_start, config)
    success = bool(metrics["pyramid_offset_mm"] < config.xy_threshold_m * 1000.0
                   and metrics["stable_3s"])

    return {
        "success": success,
        "pyramid_offset_mm": float(metrics["pyramid_offset_mm"]),
        "stable_3s": bool(metrics["stable_3s"]),
        "duration": float(sim.get_time() - task_start_time),
        "logger": logger,
        "ik_converged": len(ik_failures) == 0,
        "ik_failures": ik_failures,
    }


__all__ = [
    "TaskConfig",
    "DEFAULT_CONFIG",
    "PYRAMID_BASE_HALF_SPACING",
    "pyramid_block_center",
    "run_pyramid_task",
]
