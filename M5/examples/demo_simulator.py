"""
demo_simulator.py - 演示 Simulator 类的用法

3 个小演示, 按 ESC 或关闭窗口跳到下一个:
  1. 重力下塌 (不发任何控制)
  2. PD 悬停在 home 位形
  3. 关节 sin 轨迹跟踪
"""
import sys
from pathlib import Path

import numpy as np

# 把项目根加进 sys.path, 这样 `from M5.simulator import Simulator` 能 work
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from M5.simulator import Simulator
from M5 import scene


SCENE_XML = ROOT / "assets" / "scene.xml"


def demo_1_gravity_fall():
    """演示 1: 不发任何控制, 看机械臂在重力下塌下去."""
    print("\n=== Demo 1: 不发控制, 重力作用 (5 秒) ===")
    print("观察: 机械臂应该会因为重力慢慢往下倒")
    sim = Simulator(SCENE_XML, render=True, realtime=True)
    sim.set_joint_torque(np.zeros(7))
    sim.set_gripper_width(0.08)
    sim.step_for(5.0)
    sim.close()


def demo_2_pd_hold():
    """演示 2: PD + 重力补偿, 悬停在 home 位形."""
    print("\n=== Demo 2: PD 悬停 (10 秒) ===")
    print("观察: 机械臂应该稳稳停在 home 位形, 不掉下去")
    sim = Simulator(SCENE_XML, render=True, realtime=True)
    q_des = scene.HOME_QPOS_ARM.copy()
    sim.set_gripper_width(0.08)

    n_steps = int(10.0 / sim.dt)
    import time
    for _ in range(n_steps):
        step_start = time.time()
        sim.set_joint_position_target(q_des)  # 内部 PD + 重力补偿
        sim.step()
        if not sim.is_viewer_running():
            break
        # 实时节流
        sleep_t = sim.dt - (time.time() - step_start)
        if sleep_t > 0:
            time.sleep(sleep_t)
    sim.close()


def demo_3_sin_tracking():
    """演示 3: 第 4 关节做 sin 摆动, 验证 set_joint_position_target."""
    print("\n=== Demo 3: 第 4 关节 sin 摆动 (15 秒) ===")
    print("观察: 第 4 个关节 (肘部) 应该缓慢来回摆动")
    sim = Simulator(SCENE_XML, render=True, realtime=True)
    sim.set_gripper_width(0.04)  # 半开

    duration = 15.0
    amplitude = 0.3   # rad
    freq = 0.2        # Hz
    q_home = scene.HOME_QPOS_ARM.copy()

    n_steps = int(duration / sim.dt)
    import time
    for _ in range(n_steps):
        step_start = time.time()
        t = sim.get_time()
        q_des = q_home.copy()
        q_des[3] += amplitude * np.sin(2 * np.pi * freq * t)
        sim.set_joint_position_target(q_des)
        sim.step()
        if not sim.is_viewer_running():
            break
        sleep_t = sim.dt - (time.time() - step_start)
        if sleep_t > 0:
            time.sleep(sleep_t)

    # 末端位姿打印
    q, dq = sim.get_joint_state()
    T_ee = sim.get_ee_pose()
    T_tcp = sim.get_tcp_pose()
    print(f"\n最终关节角:   {q}")
    print(f"末端 flange 位置:  {T_ee[:3, 3]}")
    print(f"末端 TCP 位置:     {T_tcp[:3, 3]}")

    sim.close()


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--demo", type=int, default=0,
                        help="0=全部, 1/2/3=单个 demo")
    args = parser.parse_args()

    demos = {1: demo_1_gravity_fall, 2: demo_2_pd_hold, 3: demo_3_sin_tracking}
    if args.demo == 0:
        for fn in demos.values():
            fn()
    else:
        demos[args.demo]()


if __name__ == "__main__":
    main()
