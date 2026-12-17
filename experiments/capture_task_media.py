"""Capture offscreen screenshots and videos for stacking task demos.

Outputs:
  - screenshots: results/shortcuts/{stacking,pyramid}/
  - videos:      results/videos/{stacking,pyramid}/

The script runs the normal M6 pipelines headlessly and wraps sim.step() plus
the pipeline Logger at runtime.  This keeps task logic unchanged while allowing
continuous video capture and one screenshot two seconds into the final settle
stage for each controller.
"""
from __future__ import annotations

import argparse
import io
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import mujoco
import numpy as np
from PIL import Image

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from M5 import scene  # noqa: E402
from M5.simulator import Simulator  # noqa: E402
from experiments.run_pyramid import _controller_factories as pyramid_controller_factories  # noqa: E402
from experiments.run_pyramid import SCENE_XML as PYRAMID_SCENE_XML  # noqa: E402
from experiments.run_stacking import _controller_factories as stacking_controller_factories  # noqa: E402
from experiments.run_stacking import SCENE_XML as STACKING_SCENE_XML  # noqa: E402
from M6 import pipeline as stacking_pipeline  # noqa: E402
from M6 import pipeline_pyramid  # noqa: E402


CONTROLLER_ORDER = (
    "pd_gravity",
    "computed_torque",
    "cartesian_impedance",
)


@dataclass(frozen=True)
class CameraPreset:
    lookat: tuple[float, float, float]
    distance: float
    azimuth: float
    elevation: float


# Approximate the user-provided stacking screenshot: oblique front/top view with
# the robot and tower both visible.
STACKING_CAMERA = CameraPreset(
    lookat=(0.46, 0.02, 0.28),
    distance=1.65,
    azimuth=138.0,
    elevation=-18.0,
)

# Pyramid is laid out along x, so a side/top view from the y direction shows the
# lower-two / upper-one shape clearly.
PYRAMID_CAMERA = CameraPreset(
    lookat=(0.52, 0.00, 0.20),
    distance=1.35,
    azimuth=90.0,
    elevation=-16.0,
)


@dataclass(frozen=True)
class TaskSpec:
    name: str
    scene_xml: Path
    pipeline_module: object
    run_task: Callable
    controller_factories: Callable
    camera: CameraPreset


TASKS = {
    "stacking": TaskSpec(
        name="stacking",
        scene_xml=STACKING_SCENE_XML,
        pipeline_module=stacking_pipeline,
        run_task=stacking_pipeline.run_stacking_task,
        controller_factories=stacking_controller_factories,
        camera=STACKING_CAMERA,
    ),
    "pyramid": TaskSpec(
        name="pyramid",
        scene_xml=PYRAMID_SCENE_XML,
        pipeline_module=pipeline_pyramid,
        run_task=pipeline_pyramid.run_pyramid_task,
        controller_factories=pyramid_controller_factories,
        camera=PYRAMID_CAMERA,
    ),
}


class AviMjpegWriter:
    """Small dependency-free MJPEG AVI writer."""

    def __init__(self, path: Path, *, width: int, height: int, fps: float):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self._f = self.path.open("wb")
        self._index: list[tuple[int, int]] = []
        self._max_frame_size = 0
        self._movi_list_size = 4
        self._write_header(total_frames=0, max_frame_size=0, movi_list_size=4)
        self._movi_data_start = self._f.tell()

    @property
    def frame_count(self) -> int:
        return len(self._index)

    def add_frame(self, rgb: np.ndarray) -> None:
        arr = np.asarray(rgb, dtype=np.uint8)
        if arr.shape != (self.height, self.width, 3):
            raise ValueError(
                f"frame must have shape {(self.height, self.width, 3)}, got {arr.shape}"
            )

        buf = io.BytesIO()
        Image.fromarray(arr, mode="RGB").save(buf, format="JPEG", quality=90)
        payload = buf.getvalue()

        chunk_start = self._f.tell()
        self._f.write(b"00dc")
        self._f.write(struct.pack("<I", len(payload)))
        self._f.write(payload)
        if len(payload) % 2:
            self._f.write(b"\0")

        offset = chunk_start - self._movi_data_start
        self._index.append((offset, len(payload)))
        self._max_frame_size = max(self._max_frame_size, len(payload))

    def close(self) -> None:
        if self._f.closed:
            return

        movi_end = self._f.tell()
        self._movi_list_size = movi_end - (self._movi_data_start - 4)

        idx_payload_size = 16 * len(self._index)
        self._f.write(b"idx1")
        self._f.write(struct.pack("<I", idx_payload_size))
        for offset, size in self._index:
            self._f.write(b"00dc")
            self._f.write(struct.pack("<III", 0x10, offset, size))

        file_size = self._f.tell()
        self._f.seek(0)
        self._write_header(
            total_frames=len(self._index),
            max_frame_size=self._max_frame_size,
            movi_list_size=self._movi_list_size,
            riff_size=file_size - 8,
        )
        self._f.close()

    def _write_header(
        self,
        *,
        total_frames: int,
        max_frame_size: int,
        movi_list_size: int,
        riff_size: int = 0,
    ) -> None:
        fps_int = max(1, int(round(self.fps)))
        usec_per_frame = int(round(1_000_000.0 / self.fps))

        avih = (
            b"avih"
            + struct.pack("<I", 56)
            + struct.pack(
                "<IIIIIIIIII4I",
                usec_per_frame,
                0,
                0,
                0x10,
                int(total_frames),
                0,
                1,
                int(max_frame_size),
                self.width,
                self.height,
                0,
                0,
                0,
                0,
            )
        )

        strh = (
            b"strh"
            + struct.pack("<I", 56)
            + struct.pack(
                "<4s4sIHHIIIIIIIIhhhh",
                b"vids",
                b"MJPG",
                0,
                0,
                0,
                0,
                1,
                fps_int,
                0,
                int(total_frames),
                int(max_frame_size),
                0xFFFFFFFF,
                0,
                0,
                0,
                self.width,
                self.height,
            )
        )

        strf = (
            b"strf"
            + struct.pack("<I", 40)
            + struct.pack(
                "<IiiHH4sIiiII",
                40,
                self.width,
                self.height,
                1,
                24,
                b"MJPG",
                int(max_frame_size),
                0,
                0,
                0,
                0,
            )
        )

        strl_body = strh + strf
        strl = b"LIST" + struct.pack("<I", len(strl_body) + 4) + b"strl" + strl_body
        hdrl_body = avih + strl
        hdrl = b"LIST" + struct.pack("<I", len(hdrl_body) + 4) + b"hdrl" + hdrl_body
        header = (
            b"RIFF"
            + struct.pack("<I", int(riff_size))
            + b"AVI "
            + hdrl
            + b"LIST"
            + struct.pack("<I", int(movi_list_size))
            + b"movi"
        )
        self._f.write(header)


class MediaRecorder:
    def __init__(
        self,
        sim: Simulator,
        *,
        camera: CameraPreset,
        screenshot_path: Path,
        video_path: Path,
        width: int,
        height: int,
        fps: float,
        screenshot_delay: float,
        capture_screenshot: bool,
        capture_video: bool,
    ):
        self.sim = sim
        self.screenshot_path = screenshot_path
        self.video_path = video_path
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self.screenshot_delay = float(screenshot_delay)
        self.capture_screenshot = bool(capture_screenshot)
        self.capture_video = bool(capture_video)

        offwidth = int(sim.mj_model.vis.global_.offwidth)
        offheight = int(sim.mj_model.vis.global_.offheight)
        if self.width > offwidth or self.height > offheight:
            raise ValueError(
                f"Requested render size {self.width}x{self.height} exceeds "
                f"MuJoCo offscreen framebuffer {offwidth}x{offheight}. "
                f"Use --width <= {offwidth} and --height <= {offheight}, "
                "or increase <visual><global offwidth/offheight> in assets/scene.xml."
            )

        self.renderer = mujoco.Renderer(
            sim.mj_model,
            height=self.height,
            width=self.width,
        )
        self.camera = _make_camera(camera)

        self.writer = (
            AviMjpegWriter(video_path, width=self.width, height=self.height, fps=self.fps)
            if self.capture_video
            else None
        )
        self._frame_period = 1.0 / self.fps
        self._next_frame_t = 0.0
        self._screenshot_target_t: float | None = None
        self._screenshot_done = False

    def close(self) -> None:
        if self.writer is not None:
            self.writer.close()
        close = getattr(self.renderer, "close", None)
        if callable(close):
            close()

    def on_log(self, t: float, stage_index: object, final_stage_index: int) -> None:
        if not self.capture_screenshot or self._screenshot_target_t is not None:
            return
        try:
            stage = int(round(float(np.asarray(stage_index).reshape(()))))
        except (TypeError, ValueError):
            return
        if stage == int(final_stage_index):
            self._screenshot_target_t = float(t) + self.screenshot_delay

    def capture_initial_frame(self) -> None:
        if self.capture_video:
            self._capture_video_frame()
            self._next_frame_t = self._frame_period

    def after_step(self) -> None:
        t = self.sim.get_time()
        if self.capture_video and t + 1e-12 >= self._next_frame_t:
            self._capture_video_frame()
            while self._next_frame_t <= t + 1e-12:
                self._next_frame_t += self._frame_period

        if (
            self.capture_screenshot
            and not self._screenshot_done
            and self._screenshot_target_t is not None
            and t + 1e-12 >= self._screenshot_target_t
        ):
            self._save_screenshot()

    def ensure_screenshot(self) -> None:
        if self.capture_screenshot and not self._screenshot_done:
            self._save_screenshot()

    def _render(self) -> np.ndarray:
        self.renderer.update_scene(self.sim.mj_data, camera=self.camera)
        return self.renderer.render().copy()

    def _capture_video_frame(self) -> None:
        if self.writer is None:
            return
        self.writer.add_frame(self._render())

    def _save_screenshot(self) -> None:
        self.screenshot_path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(self._render(), mode="RGB").save(self.screenshot_path)
        self._screenshot_done = True


def _make_camera(preset: CameraPreset) -> mujoco.MjvCamera:
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = np.asarray(preset.lookat, dtype=np.float64)
    camera.distance = float(preset.distance)
    camera.azimuth = float(preset.azimuth)
    camera.elevation = float(preset.elevation)
    return camera


def _expand_tasks(value: str) -> list[str]:
    if value == "both":
        return ["stacking", "pyramid"]
    return [value]


def _expand_controllers(value: str) -> list[str]:
    if value == "all":
        return list(CONTROLLER_ORDER)
    controllers = [part.strip() for part in value.split(",") if part.strip()]
    unknown = sorted(set(controllers) - set(CONTROLLER_ORDER))
    if unknown:
        raise ValueError(f"unknown controller(s): {unknown}")
    return controllers


def _final_stage_index() -> int:
    # Each block uses seven stages; one final settle stage follows all blocks.
    return scene.N_BLOCKS * 7 + 1


def capture_one(
    task: TaskSpec,
    controller_name: str,
    *,
    width: int,
    height: int,
    fps: float,
    screenshot_delay: float,
    screenshots_root: Path,
    videos_root: Path,
    capture_screenshot: bool,
    capture_video: bool,
) -> None:
    factories = task.controller_factories()
    if controller_name not in factories:
        raise ValueError(f"controller {controller_name!r} is not available for {task.name}")

    screenshot_path = (
        screenshots_root
        / task.name
        / f"{task.name}_{controller_name}_settle_plus_{screenshot_delay:.1f}s.png"
    )
    video_path = videos_root / task.name / f"{task.name}_{controller_name}.avi"

    with Simulator(task.scene_xml, render=False, realtime=False) as sim:
        sim.reset_to_home()
        recorder = MediaRecorder(
            sim,
            camera=task.camera,
            screenshot_path=screenshot_path,
            video_path=video_path,
            width=width,
            height=height,
            fps=fps,
            screenshot_delay=screenshot_delay,
            capture_screenshot=capture_screenshot,
            capture_video=capture_video,
        )

        original_step = sim.step
        original_logger = task.pipeline_module.Logger
        final_stage = _final_stage_index()

        def step_with_capture() -> None:
            original_step()
            recorder.after_step()

        class CapturingLogger(original_logger):
            def log(self, t, **kwargs):  # noqa: ANN001 - match Logger API.
                recorder.on_log(t, kwargs.get("stage_index"), final_stage)
                return super().log(t, **kwargs)

        sim.step = step_with_capture  # type: ignore[method-assign]
        task.pipeline_module.Logger = CapturingLogger
        try:
            recorder.capture_initial_frame()
            result = task.run_task(sim, factories[controller_name](), randomize=False)
            recorder.ensure_screenshot()
        finally:
            task.pipeline_module.Logger = original_logger
            sim.step = original_step  # type: ignore[method-assign]
            recorder.close()

    print(
        f"{task.name}/{controller_name}: "
        f"success={result['success']} "
        f"offset={_offset_from_result(task.name, result):.3f}mm "
        f"stable={result['stable_3s']} "
        f"duration={result['duration']:.2f}s"
    )
    if capture_screenshot:
        print(f"  screenshot: {screenshot_path}")
    if capture_video:
        print(f"  video:      {video_path}")


def _offset_from_result(task_name: str, result: dict) -> float:
    if task_name == "pyramid":
        return float(result["pyramid_offset_mm"])
    return float(result["stack_offset_mm"])


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture FR3 stacking/pyramid screenshots and MJPEG AVI videos."
    )
    parser.add_argument(
        "--task",
        choices=["stacking", "pyramid", "both"],
        default="both",
        help="Task to capture.",
    )
    parser.add_argument(
        "--controllers",
        default="all",
        help="Comma-separated controllers or 'all'.",
    )
    parser.add_argument("--width", type=int, default=1280, help="Render width.")
    parser.add_argument("--height", type=int, default=720, help="Render height.")
    parser.add_argument("--fps", type=float, default=30.0, help="Video FPS.")
    parser.add_argument(
        "--screenshot-delay",
        type=float,
        default=2.0,
        help="Seconds after final settle starts to save the screenshot.",
    )
    parser.add_argument(
        "--screenshots-root",
        type=Path,
        default=PROJECT_ROOT / "results" / "shortcuts",
        help="Root directory for screenshots.",
    )
    parser.add_argument(
        "--videos-root",
        type=Path,
        default=PROJECT_ROOT / "results" / "videos",
        help="Root directory for videos.",
    )
    parser.add_argument(
        "--no-screenshots",
        action="store_true",
        help="Do not save final-settle screenshots.",
    )
    parser.add_argument(
        "--no-videos",
        action="store_true",
        help="Do not save continuous videos.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    task_names = _expand_tasks(args.task)
    controller_names = _expand_controllers(args.controllers)

    capture_screenshot = not args.no_screenshots
    capture_video = not args.no_videos
    if not capture_screenshot and not capture_video:
        raise ValueError("nothing to capture: both screenshots and videos are disabled")

    for task_name in task_names:
        task = TASKS[task_name]
        for controller_name in controller_names:
            capture_one(
                task,
                controller_name,
                width=args.width,
                height=args.height,
                fps=args.fps,
                screenshot_delay=args.screenshot_delay,
                screenshots_root=args.screenshots_root,
                videos_root=args.videos_root,
                capture_screenshot=capture_screenshot,
                capture_video=capture_video,
            )


if __name__ == "__main__":
    main()
