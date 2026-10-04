"""Render one still per scene camera (640x480) to outputs/, plus small copies in docs/media/.

Usage:  python scripts/render_cameras.py [--key home] [--settle 0.5]
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from burgers import runtime  # noqa: E402

runtime.headless()

import argparse  # noqa: E402

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from burgers.paths import MEDIA, OUTPUTS  # noqa: E402
from burgers.robot import make_renderer  # noqa: E402
from burgers.scene import build_model  # noqa: E402

CAMERAS = ("front_cam", "top_cam", "wrist_cam")


def render_stills(key: str = "home", settle: float = 0.5, size: tuple[int, int] = (640, 480)) -> dict[str, np.ndarray]:
    """Settle the scene at a keyframe and render every camera; returns name -> RGB image."""
    m, _, _ = build_model()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    for _ in range(int(settle / m.opt.timestep)):
        mujoco.mj_step(m, d)
    r = make_renderer(m, size[1], size[0])
    out = {}
    try:
        for cam in CAMERAS:
            r.update_scene(d, camera=cam)
            out[cam] = r.render().copy()
        # overview from a free camera for the docs
        fc = mujoco.MjvCamera()
        fc.lookat[:] = [0.10, 0.02, 0.12]
        fc.distance, fc.azimuth, fc.elevation = 1.05, 155, -28
        r.update_scene(d, camera=fc)
        out["overview"] = r.render().copy()
    finally:
        r.close()
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--key", default="home")
    ap.add_argument("--settle", type=float, default=0.5)
    args = ap.parse_args()
    OUTPUTS.mkdir(exist_ok=True)
    MEDIA.mkdir(parents=True, exist_ok=True)
    for name, img in render_stills(args.key, args.settle).items():
        Image.fromarray(img).save(OUTPUTS / f"{name}.png")
        Image.fromarray(img).resize((320, 240), Image.LANCZOS).save(MEDIA / f"{name}_small.png", optimize=True)
        print("saved", OUTPUTS / f"{name}.png")


if __name__ == "__main__":
    main()
