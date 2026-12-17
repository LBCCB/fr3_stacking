# -*- coding: utf-8 -*-
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from M3.trajectory import plan_joint_trajectory, plan_cartesian_trajectory
import os

q_start = np.array([0.0, -0.78, 0.0, -2.35, 0.0, 1.57, 0.78])
q_end = np.array([0.5, -0.2, 0.3, -1.5, 0.2, 1.0, 0.5])
duration = 2.0
times = np.linspace(0, duration, 200)

# FK-computed poses (hardcoded to avoid M1 dependency on this branch)
pose_start = np.array([
    [0.710913538012277, -0.703279419200410, 0.000000000000000, 0.308348251710872],
    [-0.703279419200410, -0.710913538012277, -0.000000000000000, -0.000000000000000],
    [0.000000000000000, -0.000000000000000, -1.000000000000000, 0.698474993394712],
    [0.000000000000000, 0.000000000000000, 0.000000000000000, 1.000000000000000],
])
pose_end = np.array([
    [0.883646810304740, 0.362876953826899, -0.295784771446349, 0.291349398315174],
    [0.335173360646299, -0.931478499449696, -0.141444771469322, 0.350232814769593],
    [-0.326844202872446, 0.025848045269479, -0.944724693021423, 0.810893497965952],
    [0.000000000000000, 0.000000000000000, 0.000000000000000, 1.000000000000000],
])

# Plan all trajectories
traj_quintic = plan_joint_trajectory(q_start, q_end, duration, method="quintic")
traj_lspb = plan_joint_trajectory(q_start, q_end, duration, method="lspb")
traj_cart = plan_cartesian_trajectory(pose_start, pose_end, duration)

q_mid = 0.5 * (q_start + q_end) + np.array([0.1, -0.1, 0.05, -0.05, 0.1, -0.1, 0.05])
traj_bspline = plan_joint_trajectory(
    q_start, q_end, duration, method="bspline",
    waypoints=[q_start, q_mid, q_end],
    waypoint_times=[0, 1.0, duration]
)

traj_configs = [
    ("Quintic Polynomial", traj_quintic, "tab:blue"),
    ("LSPB (Trapezoidal)", traj_lspb, "tab:orange"),
    ("B-Spline (via waypoint)", traj_bspline, "tab:purple"),
]

cart_v_lin = np.array([np.linalg.norm(traj_cart(t)["twist"][:3]) for t in times])
cart_a_lin = np.array([np.linalg.norm(traj_cart(t)["acc"][:3]) for t in times])

out_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'results')
os.makedirs(out_dir, exist_ok=True)

# ===== Figure 1: Velocity =====
fig1, axes1 = plt.subplots(3, 2, figsize=(14, 12))
fig1.suptitle("Joint Velocity Profiles dq(t)", fontsize=16, fontweight="bold")

for idx, (name, traj, color) in enumerate(traj_configs):
    dq_data = np.array([traj(t)["dq"] for t in times])
    ax = axes1[idx // 2][idx % 2]
    for j in range(7):
        ax.plot(times, dq_data[:, j], label=f"Joint {j+1}", linewidth=1.0)
    ax.set_title(name, fontsize=13)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Velocity (rad/s)")
    ax.legend(loc="upper right", fontsize=6, ncol=4)
    ax.grid(True, alpha=0.3)

ax_cv = axes1[2][0]
ax_cv.plot(times, cart_v_lin, color="tab:green", linewidth=2)
ax_cv.set_title("Cartesian Linear Velocity Magnitude", fontsize=13)
ax_cv.set_xlabel("Time (s)")
ax_cv.set_ylabel("Velocity (m/s)")
ax_cv.grid(True, alpha=0.3)

ax_comp1 = axes1[2][1]
for name, traj, color in traj_configs:
    dq_j1 = [traj(t)["dq"][0] for t in times]
    ax_comp1.plot(times, dq_j1, label=name, color=color, linewidth=1.5)
ax_comp1.set_title("Joint 1 Velocity - All Methods", fontsize=13)
ax_comp1.set_xlabel("Time (s)")
ax_comp1.set_ylabel("Velocity (rad/s)")
ax_comp1.legend(fontsize=9)
ax_comp1.grid(True, alpha=0.3)

plt.tight_layout()
vpath = os.path.join(out_dir, 'velocity_profiles.png')
fig1.savefig(vpath, dpi=150, bbox_inches="tight")
print(f"Saved: {vpath}")

# ===== Figure 2: Acceleration =====
fig2, axes2 = plt.subplots(3, 2, figsize=(14, 12))
fig2.suptitle("Joint Acceleration Profiles ddq(t)", fontsize=16, fontweight="bold")

for idx, (name, traj, color) in enumerate(traj_configs):
    ddq_data = np.array([traj(t)["ddq"] for t in times])
    ax = axes2[idx // 2][idx % 2]
    for j in range(7):
        ax.plot(times, ddq_data[:, j], label=f"Joint {j+1}", linewidth=1.0)
    ax.set_title(name, fontsize=13)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Acceleration (rad/s^2)")
    ax.legend(loc="upper right", fontsize=6, ncol=4)
    ax.grid(True, alpha=0.3)
    ax.axhline(y=0, color="black", linewidth=0.5, linestyle="--")

ax_ca = axes2[2][0]
ax_ca.plot(times, cart_a_lin, color="tab:green", linewidth=2)
ax_ca.set_title("Cartesian Linear Acceleration Magnitude", fontsize=13)
ax_ca.set_xlabel("Time (s)")
ax_ca.set_ylabel("Acceleration (m/s^2)")
ax_ca.grid(True, alpha=0.3)
ax_ca.axhline(y=0, color="black", linewidth=0.5, linestyle="--")

ax_comp2 = axes2[2][1]
for name, traj, color in traj_configs:
    ddq_j1 = [traj(t)["ddq"][0] for t in times]
    ax_comp2.plot(times, ddq_j1, label=name, color=color, linewidth=1.5)
ax_comp2.set_title("Joint 1 Acceleration - All Methods", fontsize=13)
ax_comp2.set_xlabel("Time (s)")
ax_comp2.set_ylabel("Acceleration (rad/s^2)")
ax_comp2.legend(fontsize=9)
ax_comp2.grid(True, alpha=0.3)
ax_comp2.axhline(y=0, color="black", linewidth=0.5, linestyle="--")

plt.tight_layout()
apath = os.path.join(out_dir, 'acceleration_profiles.png')
fig2.savefig(apath, dpi=150, bbox_inches="tight")
print(f"Saved: {apath}")
plt.close("all")
