import numpy as np
import mujoco
from pathlib import Path

_DEFAULT_XML = Path(__file__).resolve().parent.parent / "assets" / "fr3_with_hand.xml"


class GravityTerm:
    """
    机器人重力项计算器（基于 MuJoCo）
    
    重力项 g(q) 在机器人动力学方程中出现：
    τ = M(q)q̈ + C(q,q̇)q̇ + g(q)
    
    其中 g(q) 是由于重力产生的关节力矩向量
    
    实现方式：直接使用 MuJoCo 引擎计算，确保与 mj_rne 一致
    """
    
    def __init__(self, xml_path=None):
        if xml_path is None:
            xml_path = _DEFAULT_XML
        
        self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        self.data = mujoco.MjData(self.model)
        
        # 获取所有有质量的 body，包含挂载在末端的 hand
        self.body_ids = [
            bid for bid in range(1, self.model.nbody)
            if self.model.body_mass[bid] > 0.0
        ]
        
        # 从 MuJoCo 模型提取质量
        self.masses = np.array([self.model.body_mass[bid] for bid in self.body_ids])
        
        # 重力加速度向量 (世界坐标系)
        self.g_vector = np.array([0.0, 0.0, -9.81])  # m/s^2
    
    def compute_gravity_term(self, q):
        """
        计算重力项 g(q)
        
        方法：使用 MuJoCo 的雅可比矩阵直接计算
        g_i = -Σ(m_j * g^T * J_v_j[:,i]) 对于所有有质量 body j
        
        其中 J_v_j 是连杆 j 质心在世界坐标系下的线速度雅可比
        负号来自势能定义 V = -m*g^T*p，因此 g(q) = ∂V/∂q = -m*g^T*J
        
        参数:
        q: 关节角度向量 (7,)
        
        返回:
        g_q: 重力项向量 (7,)
        """
        q = self._as_joint_vector(q)
        
        # 设置 MuJoCo 状态
        self.data.qpos[:7] = q
        self.data.qvel[:7] = 0.0
        mujoco.mj_forward(self.model, self.data)
        
        g_q = np.zeros(7)
        jacp = np.zeros((3, self.model.nv))
        
        for k, bid in enumerate(self.body_ids):
            # 质心在 world frame 下的位置
            com_world = self.data.xipos[bid]
            
            # 计算该质心的线速度雅可比 (3 x nv)
            mujoco.mj_jac(self.model, self.data, jacp, None, com_world, bid)
            
            # 只取前 7 列（臂关节），不包括夹爪自身关节列
            # 注意负号：g(q) = -Σ m_j * g^T * J_v_j
            g_q -= self.masses[k] * (jacp[:, :7].T @ self.g_vector)
        
        return g_q
    
    def _as_joint_vector(self, q):
        """确保输入是长度为 7 的 numpy 数组"""
        q = np.asarray(q, dtype=np.float64).ravel()
        if q.shape[0] != 7:
            raise ValueError(f"Expected 7 joint values, got {q.shape[0]}")
        return q
    
    def compute_gravity_potential_energy(self, q):
        """
        计算系统的重力势能
        
        V = -Σ(m_i * g^T * p_ci)
        
        注意负号：标准定义中，重力向下时势能为负
        g_vector = [0, 0, -9.81]，所以 V = -m*g^T*p = m*9.81*z
        
        其中 p_ci 是第 i 个连杆质心的位置向量
        
        参数:
        q: 关节角度向量
        
        返回:
        V: 总重力势能
        """
        q = self._as_joint_vector(q)
        
        # 设置 MuJoCo 状态
        self.data.qpos[:7] = q
        self.data.qvel[:7] = 0.0
        mujoco.mj_forward(self.model, self.data)
        
        V = 0.0
        for k, bid in enumerate(self.body_ids):
            # 质心在 world frame 下的位置
            com_world = self.data.xipos[bid]
            # 累加势能：V = -m * g^T * p（注意负号）
            V -= self.masses[k] * np.dot(self.g_vector, com_world)
        
        return V
    
    def compute_gravity_numerical_gradient(self, q, eps=1e-6):
        """
        通过数值梯度方法计算重力项（用于验证）
        
        g(q) = ∂V/∂q ≈ [V(q+eps) - V(q-eps)] / (2*eps)
        
        参数:
        q: 关节角度向量
        eps: 差分步长
        
        返回:
        g_numeric: 数值计算的重力项
        """
        q = self._as_joint_vector(q)
        n = len(q)
        g_numeric = np.zeros(n)
        
        for i in range(n):
            q_plus = q.copy()
            q_minus = q.copy()
            
            q_plus[i] += eps
            q_minus[i] -= eps
            
            V_plus = self.compute_gravity_potential_energy(q_plus)
            V_minus = self.compute_gravity_potential_energy(q_minus)
            
            g_numeric[i] = (V_plus - V_minus) / (2 * eps)
        
        return g_numeric


def example_usage():
    """使用示例"""
    print("Franka FR3 重力项计算示例（基于 MuJoCo）")
    print("=" * 50)
    
    # 创建重力计算器
    gravity_calc = GravityTerm()
    
    # 测试不同的关节构型
    test_configs = [
        ("零位", np.zeros(7)),
        ("伸展位形", np.array([0, -np.pi/4, 0, -3*np.pi/4, 0, np.pi/2, np.pi/4])),
        ("折叠位形", np.array([np.pi/4, np.pi/4, np.pi/4, np.pi/4, np.pi/4, np.pi/4, np.pi/4]))
    ]
    
    for name, q in test_configs:
        print(f"\n{name}: q = {np.round(q, 3)}")
        
        # 计算重力项
        g_q = gravity_calc.compute_gravity_term(q)
        print(f"重力项 g(q) = {np.round(g_q, 4)} N·m")
        
        # 计算势能
        V = gravity_calc.compute_gravity_potential_energy(q)
        print(f"重力势能 V = {np.round(V, 4)} J")
        
        # 数值验证
        g_numeric = gravity_calc.compute_gravity_numerical_gradient(q)
        print(f"数值梯度 g_num = {np.round(g_numeric, 4)} N·m")
        
        # 误差分析
        error = np.linalg.norm(g_q - g_numeric)
        print(f"解析解与数值解误差: {error:.2e}")


if __name__ == "__main__":
    example_usage()
