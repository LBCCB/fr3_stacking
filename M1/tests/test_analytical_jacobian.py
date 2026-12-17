#!/usr/bin/env python3

import sys
from pathlib import Path

import numpy as np

M1_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = M1_DIR.parent
for path in (M1_DIR, REPO_ROOT):
    path_str = str(path)
    if path_str not in sys.path:
        sys.path.insert(0, path_str)

from kinematics import (
    euler_zyx_from_rotation,
    forward_kinematics,
    jacobian_analytic,
)


def finite_diff_jacobian_analytic(q, eps=1e-8):
    """Approximate [linear velocity; ZYX Euler rates] with finite differences."""
    J_num = np.zeros((6, 7), dtype=np.float64)
    T0 = forward_kinematics(q)
    pos0 = T0[:3, 3]
    euler0 = euler_zyx_from_rotation(T0[:3, :3])

    for i in range(7):
        dq = np.zeros(7)
        dq[i] = eps
        T1 = forward_kinematics(q + dq)
        pos1 = T1[:3, 3]
        euler1 = euler_zyx_from_rotation(T1[:3, :3])

        J_num[:3, i] = (pos1 - pos0) / eps
        deuler = (euler1 - euler0 + np.pi) % (2 * np.pi) - np.pi
        J_num[3:, i] = deuler / eps

    return J_num


def main():
    joint_ranges = [
        (-2.5, 2.5),
        (-1.5, 1.5),
        (-2.5, 2.5),
        (-2.8, -0.2),
        (-2.5, 2.5),
        (0.55, 3.5),
        (-2.5, 2.5),
    ]

    np.random.seed(42)
    n_tests = 30
    errors = []

    print("Verifying analytic Jacobian with finite differences...")
    for _ in range(n_tests):
        q = np.array([np.random.uniform(low, high) for low, high in joint_ranges])
        J_ana = jacobian_analytic(q)
        J_num = finite_diff_jacobian_analytic(q)
        errors.append(np.linalg.norm(J_ana - J_num, ord="fro"))

    max_err = np.max(errors)
    mean_err = np.mean(errors)
    print(f"Frobenius error: max={max_err:.2e}, mean={mean_err:.2e}")

    if max_err < 1e-5:
        print("Analytic Jacobian verification passed")
    else:
        print("Analytic Jacobian verification warning: error is larger than expected")

    q0 = np.zeros(7)
    J0 = jacobian_analytic(q0)
    print("\nExample: analytic Jacobian at q=zeros(7):")
    print(np.array2string(J0, formatter={"float_kind": lambda x: f"{x:8.4f}"}))
    output_path = M1_DIR / "results" / "analytic_jacobian_example.csv"
    np.savetxt(output_path, J0, delimiter=",", fmt="%.6f")
    print(f"Saved {output_path}")


if __name__ == "__main__":
    main()

