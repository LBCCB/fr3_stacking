"""Batch entry point for the M6 pyramid stacking task."""
from __future__ import annotations

import argparse
import csv
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from M4.controllers import (  # noqa: E402
    CartesianImpedanceController,
    ComputedTorqueController,
    JointPDGravityController,
)
from M5.simulator import Simulator  # noqa: E402
from M6.pipeline_pyramid import run_pyramid_task  # noqa: E402


SCENE_XML = PROJECT_ROOT / "assets" / "scene.xml"
RESULTS_ROOT = PROJECT_ROOT / "results"

JOINT_KP = np.array([600, 600, 500, 500, 300, 250, 150.0], dtype=np.float64)
JOINT_KD = np.array([70, 70, 55, 55, 35, 25, 15.0], dtype=np.float64)
CART_KP = np.array([800, 800, 800, 80, 80, 80.0], dtype=np.float64)
CART_KD = np.array([80, 80, 80, 15, 15, 15.0], dtype=np.float64)


def _controller_factories():
    return {
        "pd_gravity": lambda: JointPDGravityController(Kp=JOINT_KP, Kd=JOINT_KD),
        "computed_torque": lambda: ComputedTorqueController(Kp=JOINT_KP, Kd=JOINT_KD),
        "cartesian_impedance": lambda: CartesianImpedanceController(Kp_cart=CART_KP, Kd_cart=CART_KD),
    }


def _write_rows(path: Path, rows: list[dict[str, object]], fieldnames: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _aggregate(rows: list[dict[str, object]]) -> list[dict[str, object]]:
    out = []
    for controller in sorted({str(r["controller"]) for r in rows}):
        sub = [r for r in rows if r["controller"] == controller]
        n = len(sub)
        success = np.array([bool(r["success"]) for r in sub], dtype=bool)
        stable = np.array([bool(r["stable_3s"]) for r in sub], dtype=bool)
        offsets = np.array([float(r["pyramid_offset_mm"]) for r in sub], dtype=np.float64)
        durations = np.array([float(r["duration"]) for r in sub], dtype=np.float64)
        out.append(
            {
                "controller": controller,
                "runs": n,
                "success_rate": float(np.mean(success)) if n else 0.0,
                "stable_rate": float(np.mean(stable)) if n else 0.0,
                "mean_pyramid_offset_mm": float(np.mean(offsets)) if n else 0.0,
                "max_pyramid_offset_mm": float(np.max(offsets)) if n else 0.0,
                "mean_duration_s": float(np.mean(durations)) if n else 0.0,
            }
        )
    return out


def run_batch(args: argparse.Namespace) -> Path:
    run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = args.out / f"pyramid_{run_id}"
    out_dir.mkdir(parents=True, exist_ok=True)

    rows: list[dict[str, object]] = []
    factories = _controller_factories()
    for controller_name, make_controller in factories.items():
        for trial in range(args.runs):
            seed = args.seed + trial if args.randomize else None
            with Simulator(SCENE_XML, render=args.render, realtime=args.realtime) as sim:
                if args.randomize:
                    sim.reset(randomize_blocks=True, seed=seed)
                else:
                    sim.reset_to_home()

                result = run_pyramid_task(
                    sim,
                    make_controller(),
                    randomize=args.randomize,
                )
                log_path = out_dir / f"{controller_name}_run{trial:03d}.npz"
                result["logger"].save(log_path)

            rows.append(
                {
                    "controller": controller_name,
                    "run": trial,
                    "seed": "" if seed is None else seed,
                    "success": int(bool(result["success"])),
                    "pyramid_offset_mm": float(result["pyramid_offset_mm"]),
                    "stable_3s": int(bool(result["stable_3s"])),
                    "duration": float(result["duration"]),
                    "log_path": str(log_path.relative_to(PROJECT_ROOT)),
                }
            )
            print(
                f"{controller_name} run {trial}: "
                f"success={result['success']} "
                f"offset={result['pyramid_offset_mm']:.2f}mm "
                f"stable={result['stable_3s']} "
                f"duration={result['duration']:.2f}s"
            )

    trial_fields = [
        "controller",
        "run",
        "seed",
        "success",
        "pyramid_offset_mm",
        "stable_3s",
        "duration",
        "log_path",
    ]
    _write_rows(out_dir / "trials.csv", rows, trial_fields)

    summary = _aggregate(rows)
    summary_fields = [
        "controller",
        "runs",
        "success_rate",
        "stable_rate",
        "mean_pyramid_offset_mm",
        "max_pyramid_offset_mm",
        "mean_duration_s",
    ]
    _write_rows(out_dir / "summary.csv", summary, summary_fields)

    print(f"Wrote results to {out_dir}")
    return out_dir


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run M6 pyramid trials for all controllers.")
    parser.add_argument("--runs", type=int, default=1, help="Trials per controller.")
    parser.add_argument("--seed", type=int, default=20260530, help="Base seed for randomized trials.")
    parser.add_argument("--randomize", action="store_true", help="Randomize block xy positions before each run.")
    parser.add_argument("--render", action="store_true", help="Open the MuJoCo viewer.")
    parser.add_argument(
        "--realtime",
        action="store_true",
        help="Throttle viewer runs to wall-clock realtime.",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=RESULTS_ROOT,
        help="Top-level output directory.",
    )
    return parser.parse_args()


def main() -> None:
    run_batch(parse_args())


if __name__ == "__main__":
    main()
