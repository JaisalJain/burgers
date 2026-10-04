"""Offscreen camera stills of the lab scene (front, top, wrist and an overview)."""
from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from burgers.paths import MEDIA, OUTPUTS
from burgers.runtime import make_renderer
from burgers.world.scene import build_model

CAMERAS = ("front_cam", "top_cam", "wrist_cam")


def render_stills(key: str = "home", settle: float = 0.5, size: tuple[int, int] = (640, 480)) -> dict[str, np.ndarray]:
    """Settle the scene at a keyframe and render every camera plus an overview; name -> RGB image."""
    m, _, _ = build_model()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    mujoco.mj_step(m, d, nstep=int(settle / m.opt.timestep))
    r = make_renderer(m, size[1], size[0])
    out = {}
    try:
        for cam in CAMERAS:
            r.update_scene(d, camera=cam)
            out[cam] = r.render().copy()
        fc = mujoco.MjvCamera()
        fc.lookat[:] = [0.10, 0.02, 0.12]
        fc.distance, fc.azimuth, fc.elevation = 1.05, 155, -28
        r.update_scene(d, camera=fc)
        out["overview"] = r.render().copy()
    finally:
        r.close()
    return out


def save_stills(stills: dict[str, np.ndarray], out: Path = OUTPUTS, docs: bool = False) -> list[Path]:
    """Write the stills as PNGs; with ``docs``, also refresh ``docs/media`` (camera grid + overview)."""
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for name, img in stills.items():
        p = out / f"{name}.png"
        Image.fromarray(img).save(p)
        paths.append(p)
    if docs:
        MEDIA.mkdir(parents=True, exist_ok=True)
        tiles = [np.array(Image.fromarray(stills[n]).resize((320, 240), Image.LANCZOS))
                 for n in ("front_cam", "top_cam", "wrist_cam", "overview")]
        grid = np.concatenate([np.concatenate(tiles[:2], 1), np.concatenate(tiles[2:], 1)], 0)
        Image.fromarray(grid).save(MEDIA / "cameras_grid.png", optimize=True)
        Image.fromarray(stills["overview"]).save(MEDIA / "scene_overview.png", optimize=True)
        paths += [MEDIA / "cameras_grid.png", MEDIA / "scene_overview.png"]
    return paths
