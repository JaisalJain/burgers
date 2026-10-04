"""Process setup for the scripts: rendering backend and environment checks.

Call :func:`headless` or :func:`interactive` at the top of a script, **before** anything
imports ``mujoco`` (this module deliberately does not import it).

* Headless scripts (offscreen rendering, tests) default ``MUJOCO_GL`` to ``egl``.
* Interactive viewer scripts drop ``MUJOCO_GL`` if it names an offscreen backend: the viewer
  window always uses GLFW, and an offscreen backend in the same process is not needed.
* If ROS is sourced (``/opt/ros`` on ``PYTHONPATH``) a one-line warning is printed.
"""
from __future__ import annotations

import os
import signal
import sys

EGL_HINT = ("offscreen rendering failed. Try `MUJOCO_GL=osmesa` (needs `sudo apt install libosmesa6`), "
            "or `MUJOCO_GL=glfw` when a display is available.")


def _ros_warning() -> None:
    if "/opt/ros" in os.environ.get("PYTHONPATH", ""):
        print("warning: ROS is sourced (/opt/ros on PYTHONPATH). Burgers does not need it; if imports or "
              "plugins misbehave, use a terminal without ROS sourced or run `unset PYTHONPATH`.",
              file=sys.stderr)


def headless(backend: str = "egl") -> None:
    """Prepare a process that renders offscreen (default backend: EGL)."""
    os.environ.setdefault("MUJOCO_GL", backend)
    _ros_warning()


def interactive(require_display: bool = True) -> None:
    """Prepare a process that opens the MuJoCo viewer window (GLFW)."""
    gl = os.environ.get("MUJOCO_GL")
    if gl and gl.lower() != "glfw":
        print(f"note: ignoring MUJOCO_GL={gl} for the interactive viewer (it always uses a GLFW window).",
              file=sys.stderr)
        os.environ.pop("MUJOCO_GL")
    # Ctrl+C: terminate immediately. The blocking viewer ignores Python's KeyboardInterrupt, and
    # interrupting a passive-viewer sync mid-frame can crash the GL teardown.
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    if require_display and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        print("error: no display found (DISPLAY/WAYLAND_DISPLAY unset). The viewer needs a desktop session; "
              "over SSH use the headless commands instead (e.g. scripts/run_sort.py).", file=sys.stderr)
        sys.exit(2)
    _ros_warning()
