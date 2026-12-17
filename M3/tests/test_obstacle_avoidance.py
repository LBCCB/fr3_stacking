"""
Test online obstacle avoidance trajectory planning.

Creates a Simulator, simulates three stacking scenarios and verifies
that the adaptive lift height grows as more blocks are placed on the tower.
"""
import os
import sys
import numpy as np

# Ensure we can import from the repo root
_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _REPO not in sys.path:
    sys.path.insert(0, _REPO)

from M5 import scene
from M5.simulator import Simulator
from M5.utils import mat_to_posquat
from M3.trajectory import (
    plan_obstacle_avoiding_stacking_trajectory,
    plan_obstacle_avoiding_from_simulator,
    plan_stacking_cartesian_trajectory,
)

SCENE_XML = os.path.join(_REPO, "assets", "scene.xml")


def test_no_obstacles():
    """First block: no obstacles, lift should be default 10cm."""
    print("--- Test 1: No obstacles (first block) ---")
    sim = Simulator(SCENE_XML, render=False)

    # Grasp at block_0 initial position
    T_grasp = sim.get_block_pose(0)
    T_place = np.eye(4)
    target_center = scene.tower_block_center(0)
    T_place[:3, 3] = target_center

    traj = plan_obstacle_avoiding_from_simulator(
        sim, T_grasp, T_place, total_duration=3.0,
        n_blocks_stacked=0, safe_margin=0.03
    )

    # Get mid-point poses to verify lift height
    pos_lift, _ = mat_to_posquat(traj(0.5 * traj.duration)["pose"])
    lift_height = pos_lift[2] - T_grasp[2, 3]
    print(f"  n_blocks_stacked=0, lift_height={lift_height*1000:.1f}mm (expected ~100mm)")

    assert abs(lift_height - 0.10) < 0.01, f"Expected ~100mm lift, got {lift_height*1000:.1f}mm"
    sim.close()
    print("  PASSED")


def test_one_obstacle():
    """Second block: block_0 is on tower, lift should clear it."""
    print("--- Test 2: One obstacle (second block) ---")
    sim = Simulator(SCENE_XML, render=False)

    # Simulate: block_0 is now on the tower (at tower_block_center(0))
    sim.reset_to_home()
    block0_target = scene.tower_block_center(0)
    # Set block_0 directly to tower position
    sim._set_block_pose(0, block0_target, np.array([1.0, 0.0, 0.0, 0.0]))
    import mujoco
    mujoco.mj_forward(sim._model, sim._data)

    # Now query: block_0 IS the obstacle
    T_grasp = sim.get_block_pose(1)  # pick block_1
    T_place = np.eye(4)
    target_center = scene.tower_block_center(1)
    T_place[:3, 3] = target_center

    # Plan with block_0 as obstacle
    obstacle_pose = sim.get_block_pose(0)
    traj = plan_obstacle_avoiding_stacking_trajectory(
        T_grasp, T_place, [obstacle_pose],
        total_duration=3.0, safe_margin=0.03
    )

    pos_lift, _ = mat_to_posquat(traj(0.5 * traj.duration)["pose"])
    lift_height = pos_lift[2] - T_grasp[2, 3]

    # Expected: block_0 center Z + BLOCK_SIZE/2 + margin - start_z
    block0_top = block0_target[2] + scene.BLOCK_SIZE / 2.0
    expected_min = block0_top + 0.03 - T_grasp[2, 3]
    expected_min = max(expected_min, 0.10)  # at least default

    print(f"  block_0 top Z = {block0_top*1000:.1f}mm")
    print(f"  start Z = {T_grasp[2,3]*1000:.1f}mm")
    print(f"  lift_height = {lift_height*1000:.1f}mm (expected >={expected_min*1000:.1f}mm)")

    assert lift_height >= expected_min - 0.005, (
        f"Lift too low: {lift_height*1000:.1f}mm < {expected_min*1000:.1f}mm"
    )
    sim.close()
    print("  PASSED")


def test_two_obstacles():
    """Third block: blocks 0 and 1 are on tower, lift should clear both."""
    print("--- Test 3: Two obstacles (third block) ---")
    sim = Simulator(SCENE_XML, render=False)

    sim.reset_to_home()

    # Place block_0 and block_1 on the tower
    for k in range(2):
        target = scene.tower_block_center(k)
        sim._set_block_pose(k, target, np.array([1.0, 0.0, 0.0, 0.0]))
    import mujoco
    mujoco.mj_forward(sim._model, sim._data)

    # block_2 is the one to move
    T_grasp = sim.get_block_pose(2)
    T_place = np.eye(4)
    target_center = scene.tower_block_center(2)
    T_place[:3, 3] = target_center

    obstacle_poses = [sim.get_block_pose(k) for k in range(2)]

    traj = plan_obstacle_avoiding_stacking_trajectory(
        T_grasp, T_place, obstacle_poses,
        total_duration=3.0, safe_margin=0.03
    )

    pos_lift, _ = mat_to_posquat(traj(0.5 * traj.duration)["pose"])
    lift_height = pos_lift[2] - T_grasp[2, 3]

    # Highest obstacle = block_1 on tower
    block1_target = scene.tower_block_center(1)
    block1_top = block1_target[2] + scene.BLOCK_SIZE / 2.0
    expected_min = block1_top + 0.03 - T_grasp[2, 3]
    expected_min = max(expected_min, 0.10)

    print(f"  tallest obstacle top Z = {block1_top*1000:.1f}mm")
    print(f"  start Z = {T_grasp[2,3]*1000:.1f}mm")
    print(f"  lift_height = {lift_height*1000:.1f}mm (expected >={expected_min*1000:.1f}mm)")

    assert lift_height >= expected_min - 0.005, (
        f"Lift too low for two obstacles: {lift_height*1000:.1f}mm < {expected_min*1000:.1f}mm"
    )
    sim.close()
    print("  PASSED")


def test_simulator_wrapper():
    """Test plan_obstacle_avoiding_from_simulator convenience wrapper."""
    print("--- Test 4: Simulator wrapper ---")
    sim = Simulator(SCENE_XML, render=False)

    T_grasp = sim.get_block_pose(0)
    T_place = np.eye(4)
    T_place[:3, 3] = scene.tower_block_center(0)

    # With n_blocks_stacked=0 -> no obstacles -> default 10cm lift
    traj0 = plan_obstacle_avoiding_from_simulator(
        sim, T_grasp, T_place, 3.0, n_blocks_stacked=0
    )
    _, q0 = mat_to_posquat(traj0(0.3)["pose"])
    print(f"  n_blocks_stacked=0: duration={traj0.duration:.2f}s")

    # With n_blocks_stacked=3 -> queries blocks 0,1,2
    traj3 = plan_obstacle_avoiding_from_simulator(
        sim, T_grasp, T_place, 3.0, n_blocks_stacked=3
    )
    print(f"  n_blocks_stacked=3: duration={traj3.duration:.2f}s")

    # Backward compatibility: plan_stacking_cartesian_trajectory still works
    traj_old = plan_stacking_cartesian_trajectory(T_grasp, T_place, 3.0)
    print(f"  legacy plan_stacking: duration={traj_old.duration:.2f}s")

    sim.close()
    print("  PASSED")


if __name__ == "__main__":
    test_no_obstacles()
    test_one_obstacle()
    test_two_obstacles()
    test_simulator_wrapper()
    print("\n=== All obstacle avoidance tests passed! ===")
