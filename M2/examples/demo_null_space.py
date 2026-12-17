"""Demo：零空间投影控制肘部高度，末端位姿不变。

用法（仓库根目录）::

    python -m M2.examples.demo_null_space
"""

from __future__ import annotations

import numpy as np

from M1.kinematics import forward_kinematics
from M2.ik import inverse_kinematics
from M2.null_space import inverse_kinematics_with_nullspace


def main() -> None:
    # Use a reference preferred configuration and derive T_target from it
    Q_REF = np.array([0.0, -0.5, 0.0, -1.8, 0.0, 2.0, 0.7], dtype=np.float64)
    T_target = forward_kinematics(Q_REF)

    rng = np.random.default_rng(42)
    # Start near the preferred pose to avoid clipping to limits from a far random init.
    # Use a small perturbation around Q_REF and ensure it's inside joint limits.
    q_init = Q_REF + rng.normal(scale=1e-2, size=7)

    from M2 import FRANKA_Q_MIN, FRANKA_Q_MAX
    q_init = np.clip(q_init, FRANKA_Q_MIN, FRANKA_Q_MAX)

    # Pass FR3 joint limits so both IK calls produce physically valid (in-range) solutions
    # Use more forgiving convergence parameters to match benchmarks.
    q_plain, info_plain = inverse_kinematics(
        T_target,
        q_init,
        method="dls",
        joint_limits=(FRANKA_Q_MIN, FRANKA_Q_MAX),
        max_iter=500,
        tol_pos=7e-4,
        tol_rot=7e-4,
    )
    T_plain = forward_kinematics(q_plain)
    pos_plain = T_plain[:3, 3]

    print("=== 无零空间（默认 DLS IK）===")
    print(
        f"  迭代 {info_plain['iters']} 次，"
        f"pos_err={info_plain['pos_err']:.2e}  rot_err={info_plain['rot_err']:.2e}"
    )
    print(f"  末端位置: ({pos_plain[0]:.3f}, {pos_plain[1]:.3f}, {pos_plain[2]:.3f})")
    print(f"  关节角: {np.round(q_plain, 3)}")

    # Use the same preferred configuration; null-space term will try to pull q toward it.
    q_up, info_up = inverse_kinematics_with_nullspace(
        T_target,
        q_init,
        Q_REF,
        nullspace_gain=0.25,
        joint_limits=(FRANKA_Q_MIN, FRANKA_Q_MAX),
        max_iter=500,
        tol_pos=7e-4,
        tol_rot=7e-4,
    )
    T_up = forward_kinematics(q_up)
    pos_up = T_up[:3, 3]

    print("\n=== 推肘部抬高（零空间增益 0.25）===")
    print(
        f"  迭代 {info_up['iters']} 次，"
        f"pos_err={info_up['pos_err']:.2e}  rot_err={info_up['rot_err']:.2e}"
    )
    print(f"  末端位置: ({pos_up[0]:.3f}, {pos_up[1]:.3f}, {pos_up[2]:.3f})")
    print(f"  关节角: {np.round(q_up, 3)}")

    print("\n── 对比 ──")
    print(f"  末端位置差: {np.linalg.norm(pos_up - pos_plain):.2e}")
    print(f"  肘部抬高策略 q_2: {q_plain[1]:+.3f} → {q_up[1]:+.3f}")
    print(f"  肘部抬高策略 q_3: {q_plain[2]:+.3f} → {q_up[2]:+.3f}")
    print(f"  肘部抬高策略 q_4: {q_plain[3]:+.3f} → {q_up[3]:+.3f}")


if __name__ == "__main__":
    main()
