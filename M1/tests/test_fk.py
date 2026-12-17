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

from kinematics import forward_kinematics

# 加载带 hand 的模型
XML_PATH = REPO_ROOT / "assets" / "fr3_with_hand.xml"
model = mujoco.MjModel.from_xml_path(str(XML_PATH))
data = mujoco.MjData(model)

# 关节限位（弧度）从模型读取
joint_limits = []
for i in range(7):
    joint_limits.append((model.jnt_range[i, 0], model.jnt_range[i, 1]))

np.random.seed(42)
errors_pos = []
errors_rot = []

for _ in range(100):
    q_rand = np.array([np.random.uniform(low, high) for low, high in joint_limits])
    data.qpos[:7] = q_rand
    mujoco.mj_forward(model, data)

    # MuJoCo 末端位姿 (attachment_site / flange)
    site_id = model.site("attachment_site").id
    pos_muj = data.site_xpos[site_id].copy()
    rot_muj = data.site_xmat[site_id].reshape(3, 3).copy()

    # 你的 FK
    T_mine = forward_kinematics(q_rand)
    pos_mine = T_mine[:3, 3]
    rot_mine = T_mine[:3, :3]

    pos_err = np.linalg.norm(pos_mine - pos_muj)
    rot_err = np.linalg.norm(rot_mine - rot_muj, ord='fro')
    errors_pos.append(pos_err)
    errors_rot.append(rot_err)

print(f"位置误差: max={np.max(errors_pos):.2e}, mean={np.mean(errors_pos):.2e}")
print(f"姿态误差: max={np.max(errors_rot):.2e}, mean={np.mean(errors_rot):.2e}")

assert np.max(errors_pos) < 1e-6, "FK 位置误差超标"
assert np.max(errors_rot) < 1e-6, "FK 姿态误差超标"
print("FK 验证通过")
