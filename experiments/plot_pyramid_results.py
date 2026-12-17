"""Plot batch CSV summaries and single-run NPZ logs for FR3 pyramid stacking."""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

DEFAULT_OUT = PROJECT_ROOT / "results" / "figures" / "pyramid"

REQUIRED_CSV_FIELDS = (
    "controller",
    "seed",
    "success",
    "pyramid_offset_mm",
    "stable_3s",
    "duration",
)

REQUIRED_NPZ_FIELDS = (
    "t",
    "block_poses",
    "gripper_width",
)

CONTROLLER_ORDER = (
    "pd_gravity",
    "computed_torque",
    "cartesian_impedance",
)


def _ensure_out_dir(out_dir: Path) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    return out_dir


def _save_figure(fig: plt.Figure, path: Path) -> Path:
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    return path


def _controller_order(names: set[str]) -> list[str]:
    ordered = [name for name in CONTROLLER_ORDER if name in names]
    ordered.extend(sorted(names - set(ordered)))
    return ordered


def _read_csv_rows(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        raise FileNotFoundError(f"CSV file not found: {path}")
    with path.open("r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        fieldnames = set(reader.fieldnames or [])
        missing = set(REQUIRED_CSV_FIELDS) - fieldnames
        if missing:
            required = ", ".join(REQUIRED_CSV_FIELDS)
            raise ValueError(
                f"CSV is missing fields {sorted(missing)}. "
                f"Batch plotting requires: {required}"
            )
        rows = list(reader)
    if not rows:
        raise ValueError(f"CSV has no data rows: {path}")
    return rows


def _finite_float(value: object) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return np.nan


def plot_offset_boxplot(rows: list[dict[str, str]], out_dir: Path) -> Path:
    controllers = _controller_order({row["controller"] for row in rows})
    grouped = []
    scatter_points: list[tuple[int, np.ndarray]] = []
    for idx, controller in enumerate(controllers, start=1):
        offsets = np.array(
            [
                _finite_float(row["pyramid_offset_mm"])
                for row in rows
                if row["controller"] == controller
            ],
            dtype=np.float64,
        )
        offsets = offsets[np.isfinite(offsets)]
        if offsets.size:
            grouped.append(offsets)
            scatter_points.append((idx, offsets))
        else:
            grouped.append(np.array([np.nan], dtype=np.float64))

    if not any(np.isfinite(values).any() for values in grouped):
        raise ValueError("No finite pyramid_offset_mm values found in CSV")

    finite_all = np.concatenate([values[np.isfinite(values)] for values in grouped])
    data_min = float(np.min(finite_all))
    data_max = float(np.max(finite_all))
    y_min = max(0.0, data_min - 0.45)
    y_max = max(4.0, data_max + 0.45)

    fig, ax = plt.subplots(figsize=(7.6, 4.8))
    bp = ax.boxplot(
        grouped,
        tick_labels=controllers,
        patch_artist=True,
        showfliers=False,
        widths=0.55,
    )
    for patch in bp["boxes"]:
        patch.set(facecolor="#dce9f6", edgecolor="#4f759b", linewidth=0.95)
    for whisker in bp["whiskers"]:
        whisker.set(color="#4f759b", linewidth=0.9)
    for cap in bp["caps"]:
        cap.set(color="#4f759b", linewidth=0.9)
    for median in bp["medians"]:
        median.set(color="#22313f", linewidth=1.2)

    rng = np.random.default_rng(20260531)
    for idx, offsets in scatter_points:
        jitter = rng.uniform(-0.09, 0.09, size=offsets.size)
        ax.scatter(
            np.asarray(jitter, dtype=np.float64) + idx,
            offsets,
            s=24,
            color="#d66f3f",
            alpha=0.6,
            zorder=3,
            edgecolors="none",
        )
        mean = float(np.mean(offsets))
        ax.text(
            idx,
            min(mean + 0.16, y_max - 0.08),
            f"mean={mean:.2f}",
            ha="center",
            va="bottom",
            fontsize=9,
            color="#263238",
        )

    if y_max >= 5.0:
        ax.axhline(
            5.0,
            color="#b00020",
            linestyle="--",
            linewidth=1.1,
            label="5 mm target",
        )
        ax.legend(loc="best")
    else:
        ax.text(
            0.02,
            0.95,
            "all well below 5 mm target",
            transform=ax.transAxes,
            ha="left",
            va="top",
            color="#b00020",
            fontsize=10,
        )

    ax.set_ylim(y_min, y_max)
    ax.set_title("Pyramid Offset Distribution by Controller")
    ax.set_xlabel("Controller")
    ax.set_ylabel("max XY offset (mm)")
    ax.grid(axis="y", alpha=0.28)
    return _save_figure(fig, out_dir / "offset_boxplot.png")


def _load_npz(path: Path) -> dict[str, np.ndarray]:
    if not path.exists():
        raise FileNotFoundError(f"NPZ file not found: {path}")
    with np.load(path) as f:
        missing = [name for name in REQUIRED_NPZ_FIELDS if name not in f.files]
        if missing:
            required = ", ".join(REQUIRED_NPZ_FIELDS)
            raise ValueError(
                f"NPZ is missing fields {missing}. "
                f"Single-run plotting requires: {required}"
            )
        data = {name: f[name].copy() for name in f.files}
    _validate_npz_shapes(data)
    return data


def _validate_npz_shapes(data: dict[str, np.ndarray]) -> None:
    t = np.asarray(data["t"])
    if t.ndim != 1:
        raise ValueError(f"NPZ field 't' must have shape (N,), got {t.shape}")
    n = t.shape[0]
    expected = {
        "block_poses": (n, 3, 4, 4),
        "gripper_width": (n,),
    }
    for name, shape in expected.items():
        if np.asarray(data[name]).shape != shape:
            raise ValueError(
                f"NPZ field {name!r} must have shape {shape}, got {data[name].shape}"
            )


def plot_block_and_gripper(data: dict[str, np.ndarray], out_dir: Path) -> Path:
    t = np.asarray(data["t"], dtype=np.float64)
    block_poses = np.asarray(data["block_poses"], dtype=np.float64)
    width = np.asarray(data["gripper_width"], dtype=np.float64)

    fig, (ax_block, ax_gripper) = plt.subplots(
        2,
        1,
        figsize=(8.6, 6.2),
        sharex=True,
        gridspec_kw={"height_ratios": [2.1, 1.0]},
    )
    for k in range(3):
        ax_block.plot(
            t,
            block_poses[:, k, 2, 3],
            linewidth=1.55,
            label=f"block_{k + 1}",
        )
    ax_gripper.plot(
        t,
        width,
        color="#d66f3f",
        linewidth=1.45,
        label="gripper_width",
    )

    fig.suptitle("Block Height and Gripper Width During Pyramid Stacking")
    ax_block.set_ylabel("block center z (m)")
    ax_gripper.set_ylabel("gripper width (m)")
    ax_gripper.set_xlabel("time (s)")
    ax_block.set_xlim(float(t[0]), float(t[-1]))
    ax_block.grid(alpha=0.28)
    ax_gripper.grid(alpha=0.28)
    ax_block.legend(loc="best")
    ax_gripper.legend(loc="best")
    fig.tight_layout()
    return _save_figure(fig, out_dir / "block_and_gripper.png")


def plot_from_csv(path: Path, out_dir: Path) -> list[Path]:
    rows = _read_csv_rows(path)
    return [
        plot_offset_boxplot(rows, out_dir),
    ]


def plot_from_npz(path: Path, out_dir: Path) -> list[Path]:
    data = _load_npz(path)
    return [
        plot_block_and_gripper(data, out_dir),
    ]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Plot FR3 pyramid batch CSVs and single-run NPZ logs."
    )
    parser.add_argument("--csv", type=Path, help="Path to randomized evaluation CSV.")
    parser.add_argument("--npz", type=Path, help="Path to one logger .npz file.")
    parser.add_argument(
        "--out",
        type=Path,
        default=DEFAULT_OUT,
        help="Output directory for PNG figures.",
    )
    args = parser.parse_args()
    if args.csv is None and args.npz is None:
        parser.error("Provide at least one of --csv or --npz.")
    return args


def main() -> None:
    args = parse_args()
    out_dir = _ensure_out_dir(args.out)
    written: list[Path] = []
    if args.csv is not None:
        written.extend(plot_from_csv(args.csv, out_dir))
    if args.npz is not None:
        written.extend(plot_from_npz(args.npz, out_dir))
    print("Wrote figures:")
    for path in written:
        print(f"  {path}")


if __name__ == "__main__":
    main()
