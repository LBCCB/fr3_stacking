"""
simulator.py - 对 MuJoCo 的薄封装

设计哲学:
  - 是 "Simulator" 不是 "FR3Env" (gym 风格): 直接暴露 get_*/set_*, 不强加 step(action)/reset/observation 范式
  - 接口符合 INTERFACE_SPEC v5 第 5 节
  - mj_model / mj_data 通过 @property 暴露给 M4 直接用 (它要算 M, C)

典型用法:
    sim = Simulator(SCENE_XML, render=True)
    sim.reset_to_home()
    for step in range(N):
        q, dq = sim.get_joint_state()
        tau = controller.compute(q, dq, target, sim.get_time(),
                                  mj_model=sim.mj_model, mj_data=sim.mj_data)
        sim.set_joint_torque(tau)
        sim.step()
    sim.close()
"""
from __future__ import annotations

import time
from pathlib import Path
from typing import Optional

import mujoco
import mujoco.viewer  # 子模块, 必须显式 import
import numpy as np

from . import scene
from .utils import posquat_to_mat


class Simulator:
    """对 MuJoCo 的薄封装. M2/M3/M4/M6 都通过这个类访问仿真."""

    def __init__(
        self,
        mjcf_path: str | Path,
        render: bool = False,
        realtime: bool = True,
    ):
        """
        Args:
            mjcf_path: scene.xml 路径
            render: 是否打开 viewer
            realtime: render=True 时, 是否按 wall-clock 实时节流
                      (False 表示尽快跑, 适合做评测)
        """
        mjcf_path = Path(mjcf_path)
        if not mjcf_path.exists():
            raise FileNotFoundError(f"MJCF file not found: {mjcf_path}")

        self._model = mujoco.MjModel.from_xml_path(str(mjcf_path))
        self._data = mujoco.MjData(self._model)
        self._mjcf_path = mjcf_path

        self._render = render
        self._realtime = realtime
        self._viewer = None
        if render:
            # passive viewer: 我们手动控制 step + sync, 不让 viewer 自己跑
            self._viewer = mujoco.viewer.launch_passive(self._model, self._data)

        # === 缓存关节/actuator/site 的 id, 避免每步查名字 ===
        self._arm_joint_ids = [
            mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in scene.ARM_JOINT_NAMES
        ]
        self._arm_actuator_ids = [
            mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in scene.ARM_ACTUATOR_NAMES
        ]
        self._gripper_actuator_id = mujoco.mj_name2id(
            self._model, mujoco.mjtObj.mjOBJ_ACTUATOR, scene.GRIPPER_ACTUATOR_NAME
        )
        self._flange_site_id = mujoco.mj_name2id(
            self._model, mujoco.mjtObj.mjOBJ_SITE, scene.FLANGE_SITE_NAME
        )
        self._tcp_site_id = mujoco.mj_name2id(
            self._model, mujoco.mjtObj.mjOBJ_SITE, scene.TCP_SITE_NAME
        )
        finger_joint_ids = [
            mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in ("finger_joint1", "finger_joint2")
        ]

        # 检查所有 id 都查到了
        if any(i < 0 for i in self._arm_joint_ids):
            raise RuntimeError(f"找不到所有臂关节: ids = {self._arm_joint_ids}")
        if any(i < 0 for i in self._arm_actuator_ids):
            raise RuntimeError(f"找不到所有臂 actuator: ids = {self._arm_actuator_ids}")
        if self._gripper_actuator_id < 0:
            raise RuntimeError(f"找不到 gripper actuator '{scene.GRIPPER_ACTUATOR_NAME}'")
        if self._flange_site_id < 0:
            raise RuntimeError(f"找不到 flange site '{scene.FLANGE_SITE_NAME}'")
        if self._tcp_site_id < 0:
            raise RuntimeError(f"找不到 tcp site '{scene.TCP_SITE_NAME}'")
        if any(i < 0 for i in finger_joint_ids):
            raise RuntimeError(f"找不到所有 gripper finger joints: ids = {finger_joint_ids}")

        # 关节 qpos / qvel 索引 (一般 hinge joint 是 qpos_idx, qpos_idx+1, ... 但 hinge 占 1 维, free 占 7)
        # 由于 FR3 7 个关节都是 hinge, 假设 qpos[:7] 是它们 -- 但我们用 jnt_qposadr 严格地拿
        self._arm_qpos_addr = np.array(
            [self._model.jnt_qposadr[i] for i in self._arm_joint_ids], dtype=np.int64
        )
        self._arm_qvel_addr = np.array(
            [self._model.jnt_dofadr[i] for i in self._arm_joint_ids], dtype=np.int64
        )
        self._finger_qpos_addr = [
            self._model.jnt_qposadr[i] for i in finger_joint_ids
        ]

        # 积木 freejoint 的 qpos / qvel 起始地址 (freejoint qpos 占 7, qvel 占 6)
        self._block_joint_ids = []
        self._block_qpos_addr = []
        self._block_qvel_addr = []
        for jname in scene.BLOCK_JOINT_NAMES:
            jid = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            if jid < 0:
                raise RuntimeError(f"找不到积木 freejoint '{jname}'")
            self._block_joint_ids.append(jid)
            self._block_qpos_addr.append(self._model.jnt_qposadr[jid])
            self._block_qvel_addr.append(self._model.jnt_dofadr[jid])

        # 在 home 位形上做一次 forward, 让 site_xpos 等可用
        self.reset_to_home()

    # ============================================================
    # 时间 / 步进
    # ============================================================

    @property
    def dt(self) -> float:
        """仿真步长 (秒). 由 XML <option timestep="..."/> 决定, 默认 0.002s."""
        return float(self._model.opt.timestep)

    def get_time(self) -> float:
        return float(self._data.time)

    def step(self) -> None:
        """单步前进 1 个 dt."""
        mujoco.mj_step(self._model, self._data)
        if self._viewer is not None:
            self._viewer.sync()

    def step_for(self, duration: float) -> None:
        """前进 duration 秒. render=True + realtime=True 时按 wall-clock 节流."""
        n_steps = int(np.ceil(duration / self.dt))
        for _ in range(n_steps):
            step_start = time.time()
            mujoco.mj_step(self._model, self._data)
            if self._viewer is not None:
                self._viewer.sync()
                if self._realtime:
                    sleep_t = self.dt - (time.time() - step_start)
                    if sleep_t > 0:
                        time.sleep(sleep_t)
                if not self._viewer.is_running():
                    break

    # ============================================================
    # 状态读取
    # ============================================================

    def get_joint_state(self) -> tuple[np.ndarray, np.ndarray]:
        """Returns: (q[7], dq[7])  -- 仅 7 臂关节, 不含夹爪."""
        q = self._data.qpos[self._arm_qpos_addr].copy()
        dq = self._data.qvel[self._arm_qvel_addr].copy()
        return q, dq

    def get_gripper_width(self) -> float:
        """Returns: 当前夹爪开度 (m), 范围 ~[0, 0.08]."""
        # finger_joint1 + finger_joint2 之和 = 总开度 (两个 slide joint 联动)
        return float(sum(self._data.qpos[addr] for addr in self._finger_qpos_addr))

    def get_ee_pose(self) -> np.ndarray:
        """
        Returns: 4x4 齐次矩阵, flange (attachment_site) 在 world frame 下的位姿.
        与 INTERFACE_SPEC 1.1 节 forward_kinematics(q) 等价.
        """
        # site_xpos: (n_site, 3), site_xmat: (n_site, 9) row-major
        pos = self._data.site_xpos[self._flange_site_id].copy()
        mat = self._data.site_xmat[self._flange_site_id].reshape(3, 3).copy()
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = mat
        T[:3, 3] = pos
        return T

    def get_tcp_pose(self) -> np.ndarray:
        """Returns: 4x4 齐次矩阵, 夹爪 TCP 在 world frame 下的位姿."""
        pos = self._data.site_xpos[self._tcp_site_id].copy()
        mat = self._data.site_xmat[self._tcp_site_id].reshape(3, 3).copy()
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = mat
        T[:3, 3] = pos
        return T

    def get_T_flange_to_tcp(self) -> np.ndarray:
        """
        Returns: 4x4 齐次矩阵, 从 flange 坐标系到 TCP 坐标系的固定变换.
        T_world_to_tcp = T_world_to_flange @ T_flange_to_tcp
        """
        T_wf = self.get_ee_pose()       # world -> flange
        T_wt = self.get_tcp_pose()      # world -> tcp
        # T_flange_to_tcp = (T_world_to_flange)^-1 @ T_world_to_tcp
        T_fw = np.eye(4, dtype=np.float64)
        T_fw[:3, :3] = T_wf[:3, :3].T
        T_fw[:3, 3] = -T_wf[:3, :3].T @ T_wf[:3, 3]
        return T_fw @ T_wt

    def get_block_pose(self, k: int) -> np.ndarray:
        """Returns: 4x4 齐次矩阵, 第 k 块积木 (0-indexed) 在 world frame 下的位姿."""
        if not (0 <= k < scene.N_BLOCKS):
            raise IndexError(f"block index {k} out of range [0, {scene.N_BLOCKS})")
        qpos_addr = self._block_qpos_addr[k]
        # freejoint qpos: [x, y, z, qw, qx, qy, qz]
        pos = self._data.qpos[qpos_addr:qpos_addr + 3].copy()
        quat = self._data.qpos[qpos_addr + 3:qpos_addr + 7].copy()  # wxyz
        return posquat_to_mat(pos, quat)

    def get_block_poses(self) -> np.ndarray:
        """Returns: shape (N_BLOCKS, 4, 4)."""
        out = np.zeros((scene.N_BLOCKS, 4, 4), dtype=np.float64)
        for k in range(scene.N_BLOCKS):
            out[k] = self.get_block_pose(k)
        return out

    # ============================================================
    # 控制写入
    # ============================================================

    def set_joint_torque(self, tau: np.ndarray) -> None:
        """
        tau: shape (7,), N·m. 写入臂的 motor actuator ctrl.
        超出 ctrlrange 由 MuJoCo 自动 clip.
        """
        tau = np.asarray(tau, dtype=np.float64)
        if tau.shape != (scene.N_ARM_ACTUATORS,):
            raise ValueError(f"tau must have shape ({scene.N_ARM_ACTUATORS},), got {tau.shape}")
        for i, act_id in enumerate(self._arm_actuator_ids):
            self._data.ctrl[act_id] = tau[i]

    def set_joint_position_target(
        self,
        q_des: np.ndarray,
        Kp: Optional[np.ndarray] = None,
        Kd: Optional[np.ndarray] = None,
    ) -> None:
        """
        简化位置控制: 内部用 PD + 重力补偿计算扭矩并写入 motor actuator.
        给 "快速摆到某个位形" 这种场合用 (M6 pipeline 初始化等), 不是高精度跟踪.
        高精度跟踪请用 M4 的 Controller.

        Args:
            q_des: shape (7,), 目标关节角
            Kp, Kd: 可选, 默认是一组保守增益
        """
        q_des = np.asarray(q_des, dtype=np.float64)
        if q_des.shape != (scene.N_ARM_JOINTS,):
            raise ValueError(f"q_des must have shape ({scene.N_ARM_JOINTS},), got {q_des.shape}")

        if Kp is None:
            Kp = np.array([400, 400, 350, 350, 200, 200, 200], dtype=np.float64)
        if Kd is None:
            Kd = np.array([40, 40, 35, 35, 20, 20, 20], dtype=np.float64)

        q, dq = self.get_joint_state()
        # 重力项: MuJoCo qfrc_bias 在 qvel=0, qacc=0 时就是重力
        # 这里直接用 qfrc_bias (它包含 coriolis, 但 dq 较小时近似为重力)
        # 注意: 这是简化版! M4 用的是 M1 自己推导的 gravity(q).
        g = self._data.qfrc_bias[self._arm_qvel_addr].copy()
        tau = Kp * (q_des - q) + Kd * (0.0 - dq) + g
        self.set_joint_torque(tau)

    def set_gripper_width(self, width: float) -> None:
        """
        width: 目标夹爪开度 (m), 范围 [0, 0.08]. 内部转成 actuator ctrl [0, 255].
        """
        width = float(np.clip(width, scene.GRIPPER_WIDTH_MIN, scene.GRIPPER_WIDTH_MAX))
        ctrl = width / scene.GRIPPER_WIDTH_MAX * scene.GRIPPER_CTRL_MAX
        self._data.ctrl[self._gripper_actuator_id] = ctrl

    # ============================================================
    # 重置 / 场景控制
    # ============================================================

    def reset(self, randomize_blocks: bool = False, seed: Optional[int] = None) -> None:
        """
        重置到 home 位形 + 积木回初始位置.

        Args:
            randomize_blocks: True 时, 在初始位置周围 ±2cm 随机扰动 (xy, z 不变)
            seed: 随机种子, 仅 randomize_blocks=True 时有效
        """
        self.reset_to_home()
        if randomize_blocks:
            rng = np.random.default_rng(seed)
            for k in range(scene.N_BLOCKS):
                init = scene.BLOCK_INIT_POSITIONS[k].copy()
                init[0] += rng.uniform(-0.02, 0.02)
                init[1] += rng.uniform(-0.02, 0.02)
                self._set_block_pose(k, init, np.array([1.0, 0.0, 0.0, 0.0]))
        # forward 一次让 site_xpos 等更新
        mujoco.mj_forward(self._model, self._data)

    def reset_to_home(self) -> None:
        """加载 keyframe 'home', 并把积木放回初始位置."""
        key_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_KEY, "home")
        if key_id >= 0:
            mujoco.mj_resetDataKeyframe(self._model, self._data, key_id)
        else:
            mujoco.mj_resetData(self._model, self._data)
            # 手动设臂关节
            for i, addr in enumerate(self._arm_qpos_addr):
                self._data.qpos[addr] = scene.HOME_QPOS_ARM[i]

        # 强制积木回初始位置 (keyframe 里没显式存它们的位姿, 防止 freejoint 漂移)
        for k in range(scene.N_BLOCKS):
            self._set_block_pose(
                k,
                scene.BLOCK_INIT_POSITIONS[k].copy(),
                np.array([1.0, 0.0, 0.0, 0.0]),  # 单位四元数
            )
        mujoco.mj_forward(self._model, self._data)

    def _set_block_pose(self, k: int, pos: np.ndarray, quat_wxyz: np.ndarray) -> None:
        """直接写积木 freejoint 的 qpos, 并把 qvel 清零."""
        qpos_addr = self._block_qpos_addr[k]
        qvel_addr = self._block_qvel_addr[k]
        self._data.qpos[qpos_addr:qpos_addr + 3] = pos
        self._data.qpos[qpos_addr + 3:qpos_addr + 7] = quat_wxyz
        self._data.qvel[qvel_addr:qvel_addr + 6] = 0.0

    def close(self) -> None:
        """关闭 viewer (如果开了的话)."""
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None

    def is_viewer_running(self) -> bool:
        """viewer 模式下, viewer 是否还活着 (用户没关窗)."""
        if self._viewer is None:
            return True  # headless 模式视为永远活着
        return self._viewer.is_running()

    # ============================================================
    # 给 M4 用: 底层 MuJoCo 访问
    # ============================================================

    @property
    def mj_model(self):
        """裸 MuJoCo MjModel. 给 M4 算 mass_matrix, coriolis 用."""
        return self._model

    @property
    def mj_data(self):
        """裸 MuJoCo MjData."""
        return self._data

    # ============================================================
    # context manager 支持 (with sim: ...)
    # ============================================================

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
        return False


__all__ = ["Simulator"]
