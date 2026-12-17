import numpy as np
import matplotlib.pyplot as plt
from M3.trajectory import plan_joint_trajectory, plan_cartesian_trajectory
from M1.kinematics import forward_kinematics


def run_real_deviation_experiment():

    q_start = np.array([0.0, -0.78, 0.0, -2.35, 0.0, 1.57, 0.78])
    q_end   = np.array([0.5, -0.2, 0.3, -1.5, 0.2, 1.0, 0.5])
    duration = 2.0
    times = np.linspace(0, duration, 100)

    pose_start = forward_kinematics(q_start)
    pose_end = forward_kinematics(q_end)

    # 2. 分别用两种方式规划
    # 方式 A: 关节空间五次多项式插值
    traj_joint = plan_joint_trajectory(q_start, q_end, duration, method="quintic")
    # 方式 B: 笛卡尔空间直线 + SLERP 插值
    traj_cartesian = plan_cartesian_trajectory(pose_start, pose_end, duration, method="linear_slerp")

    # 3. 收集路径点用于画图
    path_joint_3d = []
    path_cart_3d = []

    for t in times:
        # 关节空间：先获取当前时刻的 q，再用 FK 算出真实的末端三维坐标
        q_t = traj_joint(t)["q"]
        T_joint = forward_kinematics(q_t)
        path_joint_3d.append(T_joint[:3, 3]) # 提取 x, y, z

        # 笛卡尔空间：直接获取规划好的 4x4 矩阵中的坐标
        pose_t = traj_cartesian(t)["pose"]
        path_cart_3d.append(pose_t[:3, 3])

    path_joint_3d = np.array(path_joint_3d)
    path_cart_3d = np.array(path_cart_3d)

    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')

    ax.plot(path_cart_3d[:, 0], path_cart_3d[:, 1], path_cart_3d[:, 2],
            label='Cartesian Space (Perfect Straight Line)', color='green', linewidth=3)

    ax.plot(path_joint_3d[:, 0], path_joint_3d[:, 1], path_joint_3d[:, 2],
            label='Joint Space (Curved Deviation)', color='red', linestyle='--', linewidth=2)

    ax.scatter(pose_start[0, 3], pose_start[1, 3], pose_start[2, 3], color='black', s=100, label='Start')
    ax.scatter(pose_end[0, 3], pose_end[1, 3], pose_end[2, 3], color='blue', s=100, label='End')

    ax.set_title("End-Effector Trajectory Deviation")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.legend()
    plt.show()

if __name__ == "__main__":
    run_real_deviation_experiment()
