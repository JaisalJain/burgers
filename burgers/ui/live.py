"""Helpers for watching the simulation live in the passive MuJoCo viewer."""
from __future__ import annotations

import time
from collections.abc import Callable
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from burgers.robot import BurgersSim


class ViewerClosed(Exception):
    """Raised from a step hook when the viewer window has been closed."""


class LiveView:
    """Physics-step hook that syncs a passive viewer (~60 fps) and paces sim time to the wall clock.

    ``speed`` > 1 runs faster than real time (as fast as the machine allows), < 1 slower.
    """

    def __init__(self, viewer, speed: float = 1.0, fps: float = 60.0):
        self.viewer = viewer
        self.speed = max(1e-3, float(speed))
        self.period = 1.0 / fps
        self._sim0: float | None = None
        self._wall0 = 0.0
        self._next = 0.0

    def __call__(self, sim: BurgersSim) -> None:
        if self._sim0 is None or sim.t < self._sim0:          # first call or sim was reset
            self._sim0, self._wall0, self._next = sim.t, time.perf_counter(), sim.t
        if sim.t < self._next:
            return
        self._next = sim.t + self.period * self.speed
        if not self.viewer.is_running():
            raise ViewerClosed
        self.viewer.sync()
        ahead = self._wall0 + (sim.t - self._sim0) / self.speed - time.perf_counter()
        if ahead > 0:
            time.sleep(ahead)
        elif ahead < -0.25:                                    # fell behind: re-anchor, don't rush
            self._sim0, self._wall0 = sim.t, time.perf_counter()


def chain(*hooks: Callable[[BurgersSim], None] | None) -> Callable[[BurgersSim], None]:
    """Combine several step hooks into one."""
    active = [h for h in hooks if h is not None]

    def _hook(sim: BurgersSim) -> None:
        for h in active:
            h(sim)
    return _hook


def set_view(viewer, lookat=(0.10, 0.0, 0.08), distance: float = 0.95, azimuth: float = 135.0,
             elevation: float = -30.0) -> None:
    """Point the viewer's free camera at the workspace."""
    cam = viewer.cam
    cam.lookat[:] = lookat
    cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
