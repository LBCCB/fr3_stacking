"""
一次性脚本：从 MuJoCo 模型中提取 FR3 真实惯性参数
"""
# 本脚本仅用于一次性查看模型惯性参数，已不再用于生产代码（gravity_term.py 改用运行时 mj_jac 计算）。
import mujoco
from pathlib import Path

XML_PATH = Path(__file__).resolve().parent.parent / "assets" / "fr3.xml"
model = mujoco.MjModel.from_xml_path(str(XML_PATH))

print("# Auto-extracted from MuJoCo model. Do NOT hand-edit.")
print("masses = np.array([")
for i in range(1, 8):
    body_id = model.body(f"fr3_link{i}").id
    print(f"    {model.body_mass[body_id]:.6f},   # link{i}")
print("])")

print("\ncentroids = [")
for i in range(1, 8):
    body_id = model.body(f"fr3_link{i}").id
    ipos = model.body_ipos[body_id]
    print(f"    np.array([{ipos[0]:.6f}, {ipos[1]:.6f}, {ipos[2]:.6f}]),  # link{i}")
print("]")
