"""
hello_arm.py - FR3 仿真环境最小验证脚本

目标:
  1. 加载场景 XML,验证模型能跑起来
  2. 演示 MuJoCo 标准 mj_step 循环写法(M2/M3/M4 队友以后都要用)
  3. 通过简单的"重力补偿 + 关节空间 PD"让机械臂悬停不掉下来
     (用最朴素的 g(q),不依赖 M1,纯演示)

使用 (在仓库根目录下):
    python -m M5.examples.hello_arm            # 跑 viewer (实时显示)
    python -m M5.examples.hello_arm --headless # 跑 headless (打印关节角即可)

按 ESC 或关闭窗口退出。
"""
import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np


# === 路径配置 ===
# 本脚本在 M5/examples/ 下, 仓库根目录在上两层
REPO_ROOT = Path(__file__).resolve().parents[2]
ASSETS_DIR = REPO_ROOT / "assets"
SCENE_XML = ASSETS_DIR / "scene.xml"


# === FR3 关节数 ===
N_ARM = 7   # 7 个臂关节
N_GRIPPER_CTRL = 1  # 夹爪 actuator 只有 1 个 ctrl (tendon 联动两指)


def load_model_and_data():
    """加载 MuJoCo 模型,返回 (model, data)."""
    if not SCENE_XML.exists():
        raise FileNotFoundError(
            f"找不到场景 XML: {SCENE_XML}\n"
            f"请确认你在 fr3-stacking/ 目录下运行此脚本,"
            f"且 assets/scene.xml 和 assets/fr3_with_hand.xml 都存在。"
        )

    # mujoco.MjModel.from_xml_path 会自动解析 <include>,
    # 把 fr3_with_hand.xml 一起加载进来。
    # 注意:meshdir 是在 fr3_with_hand.xml 里写的 "meshes",
    # 所以 assets/meshes/ 下必须有 .obj / .stl 文件。
    model = mujoco.MjModel.from_xml_path(str(SCENE_XML))
    data = mujoco.MjData(model)

    # 加载 "home" keyframe 设置初始位形
    # qpos 是关节角(全部 9 个: 7 臂 + 2 指), ctrl 是初始控制量
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
    else:
        mujoco.mj_resetData(model, data)
        print("[警告] 找不到 'home' keyframe,使用默认零位")

    return model, data


def inspect_model(model, data):
    """打印模型基本信息,帮你验证模型加载正确."""
    print("=" * 60)
    print("模型基本信息")
    print("=" * 60)
    print(f"自由度 nv = {model.nv}  (期望: 7 臂 + 2 指 + 6×3 积木 = 27, freejoint 在 nv 里占 6 维)")
    print(f"广义坐标 nq = {model.nq}  (期望: 7 + 2 + 7×3 = 30, freejoint 在 nq 里占 7 维)")
    print(f"actuator 数 = {model.nu}  (期望: 7 臂 motor + 1 gripper = 8)")
    print()

    # 列出所有关节名,确认顺序
    print("关节列表 (前 7 个应该是 fr3_joint1~7):")
    for i in range(model.njnt):
        jnt_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
        jnt_type = ["FREE", "BALL", "SLIDE", "HINGE"][model.jnt_type[i]]
        print(f"  [{i}] {jnt_name:25s}  type={jnt_type}")
    print()

    # 列出 actuator 名
    print("Actuator 列表:")
    for i in range(model.nu):
        act_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        ctrl_range = model.actuator_ctrlrange[i]
        print(f"  [{i}] {act_name:15s}  ctrlrange=[{ctrl_range[0]:.2f}, {ctrl_range[1]:.2f}]")
    print()

    # 当前关节角(home 位形)
    print(f"home qpos[:7] (7个臂关节) = {data.qpos[:7]}")
    print(f"home qpos[7:9] (2个指关节) = {data.qpos[7:9]}")
    print("=" * 60)


def compute_gravity_simple(model, data):
    """
    用 MuJoCo 自带 RNE 算重力项 g(q)
    (注意:这只是 hello_arm 临时用,正式 Simulator 不依赖它,
     M1 会自己推导一个 gravity(q),M4 会调用 M1 的版本)

    做法: 设 qvel=0, qacc=0, 跑逆动力学得到 qfrc_bias,
          qfrc_bias 在静止时就等于重力项。

    Returns: g, shape (7,), 7 个臂关节的重力扭矩
    """
    # 暂存当前速度
    qvel_backup = data.qvel.copy()
    qacc_backup = data.qacc.copy()

    # 设静止
    data.qvel[:] = 0.0
    data.qacc[:] = 0.0
    # 跑一次前向运动学 + bias 计算
    mujoco.mj_forward(model, data)
    g = data.qfrc_bias[:N_ARM].copy()  # 前 7 个是臂

    # 恢复
    data.qvel[:] = qvel_backup
    data.qacc[:] = qacc_backup

    return g


def hold_position_control(model, data, q_des):
    """
    最朴素的"PD + 重力补偿"控制律,让机械臂悬停在 q_des:
        tau = Kp * (q_des - q) + Kd * (0 - dq) + g(q)

    Returns: tau, shape (7,)
    """
    q = data.qpos[:N_ARM]
    dq = data.qvel[:N_ARM]

    # 跟 fr3_with_hand.xml 里原来 position actuator 的增益保持一个量级
    Kp = np.array([400, 400, 350, 350, 200, 200, 200], dtype=np.float64)
    Kd = np.array([40, 40, 35, 35, 20, 20, 20], dtype=np.float64)

    g = compute_gravity_simple(model, data)
    tau = Kp * (q_des - q) + Kd * (0.0 - dq) + g

    # 量程裁剪(motor actuator 自己也会裁,但显式裁一下避免警告)
    tau_max = np.array([87, 87, 87, 87, 12, 12, 12], dtype=np.float64)
    tau = np.clip(tau, -tau_max, tau_max)

    return tau


def run_viewer(model, data, duration=30.0):
    """实时 viewer 模式: 用 PD + 重力补偿让臂悬停."""
    q_des = data.qpos[:N_ARM].copy()  # 目标 = 当前 home 位形
    print(f"\n目标关节角 q_des = {q_des}")
    print("启动 viewer... 按 ESC 或关闭窗口退出。\n")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start_t = time.time()
        while viewer.is_running() and (time.time() - start_t) < duration:
            step_start = time.time()

            # === 控制律 ===
            tau = hold_position_control(model, data, q_des)
            data.ctrl[:N_ARM] = tau
            data.ctrl[N_ARM] = 255  # 夹爪保持张开

            # === 物理步进 ===
            mujoco.mj_step(model, data)

            # === viewer 同步 (取最新数据画图) ===
            viewer.sync()

            # === 实时节流: 让 wall-clock 与 sim time 大致同步 ===
            time_until_next = model.opt.timestep - (time.time() - step_start)
            if time_until_next > 0:
                time.sleep(time_until_next)


def run_headless(model, data, duration=2.0):
    """无 viewer 模式: 跑 duration 秒, 每 0.5 秒打印一次状态."""
    q_des = data.qpos[:N_ARM].copy()
    print(f"\n目标关节角 q_des = {q_des}")
    print(f"Headless 模式,跑 {duration} 秒仿真...\n")

    print_interval = 0.5
    next_print = print_interval
    steps = 0

    while data.time < duration:
        tau = hold_position_control(model, data, q_des)
        data.ctrl[:N_ARM] = tau
        data.ctrl[N_ARM] = 255  # 夹爪保持张开

        mujoco.mj_step(model, data)
        steps += 1

        if data.time >= next_print:
            q_err = data.qpos[:N_ARM] - q_des
            print(f"  t={data.time:5.2f}s  steps={steps:5d}  "
                  f"max|q_err|={np.abs(q_err).max()*1000:6.2f}mrad  "
                  f"max|tau|={np.abs(tau).max():6.2f}Nm")
            next_print += print_interval

    print(f"\n完成。timestep={model.opt.timestep}s, 总步数={steps}")
    print(f"最终 q = {data.qpos[:N_ARM]}")
    print(f"位置误差 (q - q_des) = {data.qpos[:N_ARM] - q_des}")


def main():
    parser = argparse.ArgumentParser(description="FR3 hello world 仿真验证")
    parser.add_argument("--headless", action="store_true",
                        help="不开 viewer, 只跑仿真打印状态")
    parser.add_argument("--duration", type=float, default=30.0,
                        help="仿真时长(秒)")
    parser.add_argument("--no-control", action="store_true",
                        help="不发任何控制,看机械臂在重力下塌下去(验证 motor 模式)")
    args = parser.parse_args()

    model, data = load_model_and_data()
    inspect_model(model, data)

    if args.no_control:
        print("\n[--no-control 模式] 不发控制,观察重力效果...\n")
        with mujoco.viewer.launch_passive(model, data) as viewer:
            start_t = time.time()
            while viewer.is_running() and (time.time() - start_t) < args.duration:
                step_start = time.time()
                # data.ctrl 保持 0 (motor 模式下 = 不施加扭矩)
                mujoco.mj_step(model, data)
                viewer.sync()
                time_until_next = model.opt.timestep - (time.time() - step_start)
                if time_until_next > 0:
                    time.sleep(time_until_next)
        return

    if args.headless:
        run_headless(model, data, duration=min(args.duration, 5.0))
    else:
        run_viewer(model, data, duration=args.duration)


if __name__ == "__main__":
    main()
