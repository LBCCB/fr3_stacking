"""Randomized batch evaluation for the M6 pyramid stacking task."""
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

from M5.simulator import Simulator  # noqa: E402
from M6.pipeline_pyramid import run_pyramid_task  # noqa: E402
from experiments.run_pyramid import (  # noqa: E402
    RESULTS_ROOT,
    SCENE_XML,
    _controller_factories,
)


CSV_FIELDS = [
    "controller",
    "run",
    "seed",
    "success",
    "pyramid_offset_mm",
    "stable_3s",
    "duration",
    "exception_type",
    "exception",
]


def _write_csv(path: Path, rows: list[dict[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(rows)


def _format_float(value: object, digits: int = 3) -> str:
    try:
        x = float(value)
    except (TypeError, ValueError):
        return "nan"
    if np.isnan(x):
        return "nan"
    return f"{x:.{digits}f}"


def _summary_rows(rows: list[dict[str, object]]) -> list[dict[str, object]]:
    summary = []
    for controller in sorted({str(row["controller"]) for row in rows}):
        sub = [row for row in rows if row["controller"] == controller]
        n = len(sub)
        success = np.array([bool(int(row["success"])) for row in sub], dtype=bool)
        offsets = np.array(
            [float(row["pyramid_offset_mm"]) for row in sub],
            dtype=np.float64,
        )
        finite_offsets = offsets[np.isfinite(offsets)]
        summary.append(
            {
                "controller": controller,
                "runs": n,
                "success_rate": float(np.mean(success)) if n else 0.0,
                "mean_pyramid_offset_mm": (
                    float(np.mean(finite_offsets)) if finite_offsets.size else np.nan
                ),
                "failures": int(n - np.sum(success)),
            }
        )
    return summary


def _print_summary(rows: list[dict[str, object]]) -> None:
    summary = _summary_rows(rows)
    print()
    print("controller           runs  success_rate  mean_pyramid_offset_mm  failures")
    print("-------------------  ----  ------------  ----------------------  --------")
    for row in summary:
        print(
            f"{row['controller']:<19} "
            f"{row['runs']:>4}  "
            f"{row['success_rate']:>12.3f}  "
            f"{_format_float(row['mean_pyramid_offset_mm']):>22}  "
            f"{row['failures']:>8}"
        )


def run_evaluation(args: argparse.Namespace) -> Path:
    if args.runs < 1:
        raise ValueError("--runs must be >= 1")

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = args.out / f"pyramid_eval_runs{args.runs}_{timestamp}.csv"

    rows: list[dict[str, object]] = []
    factories = _controller_factories()
    for controller_name, make_controller in factories.items():
        for run_idx in range(args.runs):
            seed = int(args.base_seed) + run_idx
            row: dict[str, object] = {
                "controller": controller_name,
                "run": run_idx,
                "seed": seed,
                "success": 0,
                "pyramid_offset_mm": np.nan,
                "stable_3s": 0,
                "duration": np.nan,
                "exception_type": "",
                "exception": "",
            }
            try:
                with Simulator(SCENE_XML, render=args.render, realtime=False) as sim:
                    sim.reset(randomize_blocks=True, seed=seed)
                    result = run_pyramid_task(
                        sim,
                        make_controller(),
                        randomize=False,
                    )
                row.update(
                    {
                        "success": int(bool(result["success"])),
                        "pyramid_offset_mm": float(result["pyramid_offset_mm"]),
                        "stable_3s": int(bool(result["stable_3s"])),
                        "duration": float(result["duration"]),
                    }
                )
            except Exception as exc:  # noqa: BLE001 - keep batch evaluation alive.
                row["exception_type"] = type(exc).__name__
                row["exception"] = str(exc).replace("\n", " ")

            rows.append(row)
            print(
                f"{controller_name} run {run_idx} seed={seed}: "
                f"success={bool(row['success'])} "
                f"offset={_format_float(row['pyramid_offset_mm'])}mm "
                f"stable={bool(row['stable_3s'])} "
                f"duration={_format_float(row['duration'], 2)}s"
                + (
                    f" exception={row['exception_type']}: {row['exception']}"
                    if row["exception_type"]
                    else ""
                )
            )

    _write_csv(out_path, rows)
    _print_summary(rows)
    print(f"\nWrote raw results to {out_path}")
    return out_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run randomized M6 pyramid evaluations for all controllers."
    )
    parser.add_argument("--runs", type=int, default=20, help="Runs per controller.")
    parser.add_argument(
        "--base-seed",
        type=int,
        default=20260530,
        help="Base seed; run i uses base_seed + i for every controller.",
    )
    parser.add_argument("--render", action="store_true", help="Open MuJoCo viewer.")
    parser.add_argument(
        "--out",
        type=Path,
        default=RESULTS_ROOT,
        help="Directory for the raw CSV output.",
    )
    return parser.parse_args()


def main() -> None:
    run_evaluation(parse_args())


if __name__ == "__main__":
    main()
