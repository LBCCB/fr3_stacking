"""M3 - 轨迹规划 .

主要交付物:
  - Trajectory: 轨迹基类, __call__(t) 返回状态字典
  - plan_joint_trajectory: 关节空间规划 (五次多项式 / LSPB / B样条)
  - plan_cartesian_trajectory: 笛卡尔空间规划 (直线 + SLERP)
  - plan_stacking_cartesian_trajectory: 堆积木专用三段式轨迹
  - plan_obstacle_avoiding_stacking_trajectory: 在线避障版堆积木轨迹 (加分项)
  - plan_obstacle_avoiding_from_simulator: 从仿真器直接查询障碍物
  - concatenate: 多段轨迹拼接
"""

from .trajectory import (
    BSplineJointTrajectory,
    CartesianTrajectory,
    ConcatenatedTrajectory,
    LSPBJointTrajectory,
    QuinticJointTrajectory,
    Trajectory,
    concatenate,
    plan_cartesian_trajectory,
    plan_joint_trajectory,
    plan_obstacle_avoiding_from_simulator,
    plan_obstacle_avoiding_stacking_trajectory,
    plan_stacking_cartesian_trajectory,
)

__all__ = [
    "BSplineJointTrajectory",
    "CartesianTrajectory",
    "ConcatenatedTrajectory",
    "LSPBJointTrajectory",
    "QuinticJointTrajectory",
    "Trajectory",
    "concatenate",
    "plan_cartesian_trajectory",
    "plan_joint_trajectory",
    "plan_obstacle_avoiding_from_simulator",
    "plan_obstacle_avoiding_stacking_trajectory",
    "plan_stacking_cartesian_trajectory",
]
