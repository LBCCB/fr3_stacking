import sys
from pathlib import Path

import numpy as np

M1_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = M1_DIR.parent
for path in (M1_DIR, REPO_ROOT):
    path_str = str(path)
    if path_str not in sys.path:
        sys.path.insert(0, path_str)

from kinematics import forward_kinematics, jacobian


def finite_diff_jacobian(q, eps=1e-8):
    """Approximate the geometric Jacobian with finite differences."""
    J_num = np.zeros((6, 7), dtype=np.float64)
    T0 = forward_kinematics(q)
    p0 = T0[:3, 3]
    R0 = T0[:3, :3]

    for i in range(7):
        dq = np.zeros(7)
        dq[i] = eps
        T1 = forward_kinematics(q + dq)
        p1 = T1[:3, 3]
        R1 = T1[:3, :3]

        J_num[:3, i] = (p1 - p0) / eps
        dR = (R1 @ R0.T - np.eye(3)) / eps
        J_num[3:, i] = np.array([dR[2, 1], dR[0, 2], dR[1, 0]])

    return J_num


np.random.seed(42)
n_tests = 10
errors = []

print("Verifying geometric Jacobian with finite differences...")
for i in range(n_tests):
    q_test = np.random.uniform(-1, 1, 7)
    J_ana = jacobian(q_test)
    J_num = finite_diff_jacobian(q_test)
    err = np.linalg.norm(J_ana - J_num, ord="fro")
    errors.append(err)
    print(f"test {i + 1}: Frobenius error = {err:.2e}")

max_err = np.max(errors)
mean_err = np.mean(errors)
print("\nsummary:")
print(f"  max error: {max_err:.2e}")
print(f"  mean error: {mean_err:.2e}")

if max_err < 1e-5:
    print("Jacobian verification passed")
else:
    print("Jacobian verification warning: error is larger than expected")

q0 = np.zeros(7)
J0 = jacobian(q0)
print("\nExample: geometric Jacobian at q=zeros(7):")
print(np.array2string(J0, formatter={"float_kind": lambda x: f"{x:8.4f}"}))

output_path = M1_DIR / "results" / "geometric_jacobian_example.csv"
np.savetxt(output_path, J0, delimiter=",", fmt="%.6f")
print(f"Saved {output_path}")
