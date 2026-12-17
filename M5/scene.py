"""
scene.py - 场景静态常量

所有模块统一引用这里的常量,**不要在自己代码里 hardcode 坐标**!

数值与 assets/scene.xml 保持一致。如果改 XML,这里也要改(反之亦然)。
"""
from __future__ import annotations

import numpy as np


# === 积木相关 ===
BLOCK_SIZE: float = 0.05  # 立方体边长 5cm
N_BLOCKS: int = 3
BLOCK_NAMES: list[str] = ["block_1", "block_2", "block_3"]
BLOCK_JOINT_NAMES: list[str] = ["block_1_free", "block_2_free", "block_3_free"]

# === 桌面 ===
# 注意: XML 里 table body pos=(0.5, 0, -0.01), table_top geom size z=0.01
# 所以桌面上表面在世界系 z = -0.01 + 0.01 = 0.0
TABLE_TOP_Z: float = 0.0
TABLE_CENTER_XY: np.ndarray = np.array([0.5, 0.0], dtype=np.float64)
TABLE_HALF_EXTENTS: np.ndarray = np.array([0.6, 0.4, 0.01], dtype=np.float64)  # 1.2m × 0.8m × 0.02m

# === 积木初始位置 (世界系, 积木几何中心) ===
# 与 scene.xml 中 body pos 完全一致, z = TABLE_TOP_Z + BLOCK_SIZE/2 = 0.025
BLOCK_INIT_POSITIONS: np.ndarray = np.array([
    [0.45, -0.2, 0.025],   # block_1 (red)
    [0.45,  0.0, 0.025],   # block_2 (green)
    [0.45,  0.2, 0.025],   # block_3 (blue)
], dtype=np.float64)

# === 目标塔位置 (塔底面中心) ===
# 桌面上方, X 比初始积木略远 (机械臂在 X+ 方向更舒展)
TOWER_BASE_XY: np.ndarray = np.array([0.55, 0.0], dtype=np.float64)
TOWER_BASE_Z: float = TABLE_TOP_Z  # 塔底就是桌面

# 3 块叠完后, 第 k 块 (0-indexed) 的中心位置:
def tower_block_center(k: int) -> np.ndarray:
    """目标塔里第 k 块积木 (0-indexed, 0=底) 的中心世界坐标."""
    return np.array([
        TOWER_BASE_XY[0],
        TOWER_BASE_XY[1],
        TOWER_BASE_Z + (k + 0.5) * BLOCK_SIZE,
    ], dtype=np.float64)


# === 机器人结构 ===
N_ARM_JOINTS: int = 7
N_GRIPPER_JOINTS: int = 2  # finger_joint1, finger_joint2 (tendon 联动)
N_ARM_ACTUATORS: int = 7
N_GRIPPER_ACTUATORS: int = 1  # 一个 tendon-actuator 驱动两指

ARM_JOINT_NAMES: list[str] = [f"fr3_joint{i+1}" for i in range(N_ARM_JOINTS)]
ARM_ACTUATOR_NAMES: list[str] = [f"fr3_joint{i+1}" for i in range(N_ARM_ACTUATORS)]
GRIPPER_ACTUATOR_NAME: str = "gripper"

# 末端站点 (attachment_site = flange, tcp = 夹爪 TCP)
FLANGE_SITE_NAME: str = "attachment_site"
TCP_SITE_NAME: str = "tcp"

# flange -> TCP 的静态变换, 供不启动 MuJoCo 的纯运动学场景使用。
# 旋转部分来自 XML hand body quat="0.9238795 0 0 -0.3826834",
# 即 hand 绕 z 轴 -45°; tcp site 在 hand 下无额外旋转。
# 平移 z=0.1034 来自 XML 中 tcp site pos="0 0 0.1034"。
# 运行时版本见 Simulator.get_T_flange_to_tcp(), 它从 site 反算, 二者应一致。
# 若 XML 里 hand quat 或 tcp site pos 改了,这里也要同步改。
T_FLANGE_TO_TCP_STATIC: np.ndarray = np.array([
    [ 0.70710678,  0.70710678, 0.0, 0.0   ],
    [-0.70710678,  0.70710678, 0.0, 0.0   ],
    [ 0.0,         0.0,        1.0, 0.1034],
    [ 0.0,         0.0,        0.0, 1.0   ],
], dtype=np.float64)

# === 夹爪量程 ===
# Franka Hand: 单指行程 0 ~ 0.04m, 总开度 0 ~ 0.08m
GRIPPER_WIDTH_MAX: float = 0.08
GRIPPER_WIDTH_MIN: float = 0.0
GRIPPER_CTRL_MAX: float = 255.0  # XML 里 ctrlrange="0 255"
GRIPPER_CTRL_MIN: float = 0.0

# === home 位形 ===
# 与 fr3_with_hand.xml 中 keyframe "home" 一致
HOME_QPOS_ARM: np.ndarray = np.array(
    [0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853],
    dtype=np.float64,
)
HOME_GRIPPER_WIDTH: float = 0.08  # 张开


__all__ = [
    # 积木
    "BLOCK_SIZE", "N_BLOCKS", "BLOCK_NAMES", "BLOCK_JOINT_NAMES",
    "BLOCK_INIT_POSITIONS",
    # 桌面
    "TABLE_TOP_Z", "TABLE_CENTER_XY", "TABLE_HALF_EXTENTS",
    # 塔
    "TOWER_BASE_XY", "TOWER_BASE_Z", "tower_block_center",
    # 机器人
    "N_ARM_JOINTS", "N_GRIPPER_JOINTS", "N_ARM_ACTUATORS", "N_GRIPPER_ACTUATORS",
    "ARM_JOINT_NAMES", "ARM_ACTUATOR_NAMES", "GRIPPER_ACTUATOR_NAME",
    "FLANGE_SITE_NAME", "TCP_SITE_NAME", "T_FLANGE_TO_TCP_STATIC",
    # 夹爪
    "GRIPPER_WIDTH_MAX", "GRIPPER_WIDTH_MIN",
    "GRIPPER_CTRL_MAX", "GRIPPER_CTRL_MIN",
    # home
    "HOME_QPOS_ARM", "HOME_GRIPPER_WIDTH",
]
