"""最小演示：从零初值用伪逆 IK 收敛到目标末端位姿。

用法（仓库根目录）::

    python -m M2.examples.demo_pinv_ik
"""

from __future__ import annotations

import numpy as np

from M1.kinematics import forward_kinematics
from M2.ik import inverse_kinematics
from M5.utils import pose_error


def main() -> None:
    q_ref = np.array([0.0, -0.35, 0.4, -1.35, 0.05, 1.55, -0.25], dtype=np.float64)
    T_des = forward_kinematics(q_ref)
    T_des[:3, 3] += np.array([0.02, -0.015, 0.01], dtype=np.float64)

    q0 = np.zeros(7, dtype=np.float64)
    q_sol, info = inverse_kinematics(T_des, q0, method="pinv")

    T_act = forward_kinematics(q_sol)
    err6 = pose_error(T_act, T_des)

    print("伪逆 IK（pinv）")
    print(f"  迭代次数: {info['iters']}")
    print(f"  终位置误差: {info['pos_err']:.2e}  终旋转误差: {info['rot_err']:.2e}")
    print(f"  位姿误差向量范数: {np.linalg.norm(err6):.6e}")
    print(f"  q_sol: {np.array2string(q_sol, precision=4, suppress_small=True)}")


if __name__ == "__main__":
    main()
