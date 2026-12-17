from __future__ import annotations

import sys
from dataclasses import replace
from pathlib import Path

import numpy as np


PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import M6.pipeline as pipeline
from M4.controllers import JointPDGravityController
from M5.simulator import Simulator


SCENE_XML = PROJECT_ROOT / "assets" / "scene.xml"


def test_run_stacking_task_headless_smoke(monkeypatch):
    fast_config = replace(
        pipeline.DEFAULT_CONFIG,
        approach_duration=0.02,
        descend_duration=0.02,
        grasp_hold_duration=0.02,
        lift_duration=0.02,
        move_duration=0.02,
        place_duration=0.02,
        release_hold_duration=0.02,
        retreat_up_duration=0.02,
        retreat_away_duration=0.02,
        settle_duration=0.02,
    )
    monkeypatch.setattr(pipeline, "DEFAULT_CONFIG", fast_config)

    controller = JointPDGravityController(
        Kp=np.array([80, 80, 60, 60, 30, 20, 10.0], dtype=np.float64),
        Kd=np.array([12, 12, 10, 10, 6, 4, 2.0], dtype=np.float64),
    )

    with Simulator(SCENE_XML, render=False, realtime=False) as sim:
        sim.reset_to_home()
        result = pipeline.run_stacking_task(sim, controller, randomize=False)

    assert {"success", "stack_offset_mm", "stable_3s", "duration", "logger"} <= set(result)
    assert isinstance(result["success"], bool)
    assert isinstance(result["stack_offset_mm"], float)
    assert isinstance(result["stable_3s"], bool)
    assert result["duration"] > 0.0

    logger = result["logger"]
    assert len(logger) > 0
    assert logger.fields == [
        "q",
        "dq",
        "tau",
        "ee_pose",
        "tcp_pose",
        "block_poses",
        "gripper_width",
        "stage_index",
    ]
    assert logger.get_array("q").shape[1:] == (7,)
    assert logger.get_array("dq").shape[1:] == (7,)
    assert logger.get_array("tau").shape[1:] == (7,)
    assert logger.get_array("ee_pose").shape[1:] == (4, 4)
    assert logger.get_array("tcp_pose").shape[1:] == (4, 4)
    assert logger.get_array("block_poses").shape[1:] == (3, 4, 4)
