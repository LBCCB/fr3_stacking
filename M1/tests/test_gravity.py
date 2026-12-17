"""
验证重力项计算的符号和数值正确性
"""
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

from gravity_term import GravityTerm


def random_gravity_check(gravity_calc):
    """
    使用同一个 fr3_with_hand.xml 模型，对 100 个随机构型进行硬性数值对标。
    """
    model = gravity_calc.model
    data = gravity_calc.data
    joint_limits = model.jnt_range[:7].copy()

    np.random.seed(42)
    errors_inf = []
    errors_l2 = []

    for _ in range(100):
        q = np.array(
            [np.random.uniform(low, high) for low, high in joint_limits],
            dtype=np.float64,
        )

        data.qpos[:7] = q
        data.qvel[:7] = 0.0
        mujoco.mj_forward(model, data)
        g_mujoco = data.qfrc_bias[:7].copy()

        g_calc = gravity_calc.compute_gravity_term(q)
        diff = g_calc - g_mujoco
        errors_inf.append(np.linalg.norm(diff, ord=np.inf))
        errors_l2.append(np.linalg.norm(diff))

    errors_inf = np.array(errors_inf)
    errors_l2 = np.array(errors_l2)

    print("100 个随机构型重力项对标")
    print("=" * 60)
    print(f"inf-norm 误差: max={np.max(errors_inf):.2e}, mean={np.mean(errors_inf):.2e}")
    print(f"L2-norm  误差: max={np.max(errors_l2):.2e}, mean={np.mean(errors_l2):.2e}")

    return errors_inf, errors_l2


def physical_sanity_checks(gravity_calc):
    """
    保留原有物理合理性检查，仅作为辅助打印。
    """
    print("\n物理合理性检查")
    print("=" * 60)

    q_test = np.array([0, -np.pi / 4, 0, -3 * np.pi / 4, 0, np.pi / 2, np.pi / 4])
    print(f"\n测试构型: q = {np.round(q_test, 3)}")

    g_q = gravity_calc.compute_gravity_term(q_test)
    print(f"直接计算 g(q) = {np.round(g_q, 4)} N·m")

    g_numeric = gravity_calc.compute_gravity_numerical_gradient(q_test, eps=1e-6)
    print(f"数值梯度 g_num = {np.round(g_numeric, 4)} N·m")
    sign_error = np.linalg.norm(g_q - g_numeric)
    print(f"L2 误差: {sign_error:.2e} N·m")
    if sign_error < 1e-3:
        print("符号约定辅助判断：直接计算与势能数值梯度一致")
    else:
        print("符号约定辅助判断：直接计算与势能数值梯度差异较大")

    q_zero = np.zeros(7)
    g_zero = gravity_calc.compute_gravity_term(q_zero)
    print(f"\n零位 q = 0:")
    print(f"g(q) = {np.round(g_zero, 4)} N·m")
    print(f"最大关节力矩: {np.max(np.abs(g_zero)):.3f} N·m")

    q_vertical = np.array([0, 0, 0, -1.57079, 0, 1.57079, -0.7853])
    V_vertical = gravity_calc.compute_gravity_potential_energy(q_vertical)
    print(f"\n垂直位形势能 (home): V = {V_vertical:.3f} J")

    q_horizontal = np.array([0, -np.pi / 2, 0, -np.pi / 2, 0, 0, 0])
    V_horizontal = gravity_calc.compute_gravity_potential_energy(q_horizontal)
    print(f"水平位形势能: V = {V_horizontal:.3f} J")
    print(f"势能差: ΔV = {V_horizontal - V_vertical:.3f} J")

    if V_horizontal < V_vertical:
        print("势能关系辅助判断：水平位形 < 垂直位形")
    else:
        print("势能关系辅助判断：未满足水平位形 < 垂直位形")


if __name__ == "__main__":
    gravity_calc = GravityTerm()
    errors_inf, errors_l2 = random_gravity_check(gravity_calc)
    physical_sanity_checks(gravity_calc)

    max_inf = np.max(errors_inf)
    assert max_inf < 1e-3, f"100 个随机构型重力项 inf-norm 最大误差超标: {max_inf:.6e}"
    print("\n100 个随机构型重力项验证通过")
