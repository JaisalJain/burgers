"""Demonstration recorder: samples the sim at a fixed rate (30 Hz) during an episode.

Saved per episode as ``outputs/demos/episode_XXXX.npz`` (``np.savez_compressed``); keys follow
LeRobot naming so Phase 4 can convert them directly (schema in ``docs/dataset_schema.md``):

==============================  ===============  =============================================
key                             shape / dtype    meaning
==============================  ===============  =============================================
``observation.state``           (T, 7) float32   q1..q6 [rad], gripper pad opening [m]
``action``                      (T, 7) float32   commanded q1..q6 [rad], gripper command [m]
``observation.images.front``    (T, H, W, 3) u8  front_cam RGB
``observation.images.wrist``    (T, H, W, 3) u8  wrist_cam RGB
``timestamp``                   (T,) float32     nominal time, frame_index / fps (LeRobot sync)
``sim_time``                    (T,) float32     actual sim time of the sample (within one 2 ms step)
``frame_index``                 (T,) int32       0..T-1
``episode_index``               () int32
``task``                        () str           natural-language task string
``success``                     () bool          episode success flag
``fps``                         () int32
``sorted_correct`` / ``n_specimens``  () int32   episode metrics
==============================  ===============  =============================================
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from burgers.paths import OUTPUTS

if TYPE_CHECKING:
    from burgers.robot import BurgersSim

CAMERAS: dict[str, str] = {"front": "front_cam", "wrist": "wrist_cam"}


@dataclass
class EpisodeRecorder:
    """Step hook that samples state/action (and optionally images) at ``fps``.

    Use as ``sim.execute(..., on_step=recorder)``. ``record_images`` stores the dataset images
    at ``image_size``; ``video_size`` additionally keeps front|wrist frames for an mp4.
    """

    fps: int = 30
    image_size: tuple[int, int] = (320, 240)            # (W, H) of the stored images
    record_images: bool = True
    video_size: tuple[int, int] | None = None          # (W, H) per camera for video frames
    enabled: bool = True
    _t0: float = 0.0
    _next: float = 0.0
    task: str = ""
    episode_index: int = 0
    state: list[np.ndarray] = field(default_factory=list)
    action: list[np.ndarray] = field(default_factory=list)
    stamps: list[float] = field(default_factory=list)
    images: dict[str, list[np.ndarray]] = field(default_factory=dict)
    video: list[np.ndarray] = field(default_factory=list)

    def start(self, sim: "BurgersSim", task: str, episode_index: int) -> None:
        """Begin a new episode (clears buffers)."""
        self._t0 = sim.t
        self._next = sim.t
        self.task, self.episode_index = task, episode_index
        self.state, self.action, self.stamps, self.video = [], [], [], []
        self.images = {k: [] for k in CAMERAS}

    def __call__(self, sim: "BurgersSim") -> None:
        """Physics-step hook: record a sample when the next 1/fps tick is reached."""
        if not self.enabled or sim.t + 1e-9 < self._next:
            return
        self._next += 1.0 / self.fps
        self.stamps.append(sim.t - self._t0)
        self.state.append(np.append(sim.q, sim.gripper_width).astype(np.float32))
        self.action.append(np.append(sim.q_cmd, sim.grip_cmd).astype(np.float32))
        if self.record_images:
            for k, cam in CAMERAS.items():
                self.images[k].append(sim.render(cam, *self.image_size))
        if self.video_size is not None:
            self.video.append(np.concatenate([sim.render(c, *self.video_size) for c in CAMERAS.values()], axis=1))

    def __len__(self) -> int:
        return len(self.stamps)

    def save(self, success: bool, out_dir: Path = OUTPUTS / "demos", **metrics: int) -> Path:
        """Write the episode npz; returns its path."""
        out_dir.mkdir(parents=True, exist_ok=True)
        path = out_dir / f"episode_{self.episode_index:04d}.npz"
        data = {
            "observation.state": np.array(self.state, np.float32).reshape(-1, 7),
            "action": np.array(self.action, np.float32).reshape(-1, 7),
            "timestamp": (np.arange(len(self.stamps)) / self.fps).astype(np.float32),
            "sim_time": np.array(self.stamps, np.float32),
            "frame_index": np.arange(len(self.stamps), dtype=np.int32),
            "episode_index": np.int32(self.episode_index),
            "task": np.array(self.task),
            "success": np.bool_(success),
            "fps": np.int32(self.fps),
        }
        if self.record_images:
            for k in CAMERAS:
                W, H = self.image_size
                data[f"observation.images.{k}"] = np.array(self.images[k], np.uint8).reshape(-1, H, W, 3)
        data.update({k: np.int32(v) for k, v in metrics.items()})
        np.savez_compressed(path, **data)
        return path


def load_episode(path: Path | str) -> dict[str, np.ndarray]:
    """Load an episode npz into a dict."""
    with np.load(path, allow_pickle=False) as z:
        return {k: z[k] for k in z.files}
