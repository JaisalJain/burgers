# README audit: what failed and why (2026-10-04)

> **Historical record.** This audit covers an earlier README, which used the old `scripts/*.py` layout. Since v0.4 those scripts have been replaced by the `burgers` command (`burgers sim`, `demo`, `eval`, `record`, `build`, `validate`, `render`), and the checker moved to `tools/check_readme.sh`. The root causes and fixes below still apply.

**Method.**
- **Fresh clone** of `JaisalJain/burgers` into `/tmp/burgers_fresh`.
- **Clean shell:** `env -i HOME=$HOME PATH=/usr/bin:/bin DISPLAY=$DISPLAY XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR bash --noprofile --norc`.
- **ROS shell:** the same, plus `XAUTHORITY` and `WAYLAND_DISPLAY`, then `source /opt/ros/jazzy/setup.bash` (matches the development terminal).
- **Viewer windows** (native Wayland GLFW by default) were also checked through the X11 GLFW build (`PYGLFW_LIBRARY_VARIANT=x11`), so the window could be screenshotted with `xdotool` + `ffmpeg -f x11grab`.
- **Machine:** Ubuntu 24.04 GNOME (Wayland), RTX 5060, Python 3.12.3, MuJoCo 3.14.0.

## Original README commands, in order
| # | Command | Clean shell | ROS shell | Error | Root cause | Fix |
|---|---|---|---|---|---|---|
| 1 | `cd ~/burgers` | n/a | n/a | No clone step. It only works if the repo already sits at `~/burgers`. | README assumed the author's machine | README: `git clone` + `cd burgers` |
| 2 | `python3 -m venv .venv` | pass | pass | Not reproducible here (`python3-venv` is installed). A fresh Ubuntu 24.04 fails with `ensurepip is not available`. | The apt package wasn't listed | README Requirements: `sudo apt install python3-venv git`; plus a troubleshooting entry |
| 3 | `pip install -e .[dev]` | pass | pass, but prints `ERROR: pip's dependency resolver … generate-parameter-library-py 0.7.6 requires jinja2 …` and `launch-ros … requires setuptools` | Looks like a failure, though exit code 0 and `Successfully installed`. In zsh (Ubuntu's alternative shell; not installed here) the unquoted `.[dev]` is a glob → `no matches found`. | ROS's `/opt/ros/jazzy/lib/python3.12/site-packages` on `PYTHONPATH` is visible to pip's resolver. Unquoted brackets. | Quoted `pip install -e ".[dev]"` everywhere. Troubleshooting entry explains the harmless resolver noise. |
| 4 | `export MUJOCO_GL=egl` | — | — | **Suspect ruled out.** With EGL exported, `view_scene.py` opens and renders identically, because the native viewer always creates a GLFW window. | Still a needless global setting, and it would leak into other programs | Removed from the README. `burgers.runtime.headless()` sets EGL in headless scripts before `import mujoco`; `runtime.interactive()` drops an offscreen `MUJOCO_GL` for viewer scripts (with a note). |
| 5 | `python scripts/view_scene.py` | **fail** | **fail** | The window opens with the UI panels, but the 3D view stays empty grey forever (checked for 90 s; the process burns about 0.8 CPU). | Bisected: the scene builder set `visual.map.znear = 0.005`. With a model passed in memory (`viewer.launch(m, d)`, `launch_passive`), the viewer never rendered the lab. `python -m mujoco.viewer --mjcf=sim/lab.xml` was unaffected, and so was the bare-arm scene. Reverting only `znear` fixes it. | Removed the override; `sim/lab.xml` regenerated. Verified with screenshots: `view_scene.py`, `launch_passive`, and with or without `MUJOCO_GL=egl`. |
| 5b | ″ (in `env -i` without `XAUTHORITY`) | fail | — | `Authorization required … GLFWError: X11: Failed to open display :1 … could not initialize GLFW` | Environment, not the repo: the X/Wayland auth variables were stripped | Troubleshooting entry (keep `DISPLAY`, `WAYLAND_DISPLAY`, `XAUTHORITY`). With no display at all, the viewer scripts now exit with a one-line message. |
| 5c | ″, Ctrl+C | fail | fail | The blocking viewer ignores Ctrl+C. (While developing `move_to.py`, Ctrl+C during a passive-viewer sync segfaulted.) | Python's `KeyboardInterrupt` is not delivered inside the viewer's C++ loop | `runtime.interactive()` restores the default SIGINT action. Ctrl+C now exits with rc 130 and File → Quit / closing the window with rc 0, for `view_scene`, `demo` and `move_to` (tested). |
| 6 | `python scripts/run_sort.py --episodes 3 --video --record` | pass (≈60 s/episode) | pass | Not an error, but it's the quick start's second command and writes about 0.7 GB of demos plus about 90 MB of video | The quick start was about data generation, not running the robot | Moved to "Generate demonstration data" with a size warning |
| 7 | `python scripts/run_sort.py --episodes 50 --workers 8` | pass | pass | EGL in spawned worker processes works (also with `MUJOCO_GL` unset, thanks to the script default) | — | Kept under "Evaluate", with metric explanations. The no-flag default went from 5 episodes plus a raw JSON dump to 1 episode (about 15 s) with a readable summary. |
| 8 | `python -m pytest` | pass (28) | pass (28) | — | The ROS pytest plugins were already disabled in `pyproject.toml` | Now 30 tests, including `tests/test_readme_snippet.py` |
| 9 | Scripts run from outside the repo root | pass | pass | — | Paths already come from `burgers.paths` | Scripts also add the repo to `sys.path`, so they run even without the editable install |

**ROS shadowing:** none of our dependencies are shadowed. `/opt/ros/jazzy/...` contains only `mujoco_ros2_control*`, which is a different module name. Scripts now print a single warning line when `/opt/ros` is on `PYTHONPATH`.

**Missing feature:** there was no way to watch the robot work. Added `scripts/demo.py` (live sorting in the viewer, real-time paced, narrated) and `scripts/move_to.py` (named pose or XYZ, in the viewer or `--headless`).

**Lab world** (reported from a viewer screenshot):
- The banner "METALLOGRAPHY LAB | SAMPLE PREP & INSPECTION" was clipped: its text was 1393 px wide in a 1024 px texture. The cabinet label was clipped too.
- The cabinet label box had its size on the wrong axes.

Fixed: labels auto-fit, plus the ceiling, a side wall, the top-camera ceiling mount, no bench reflections, and a visible polisher cloth.

## After the fixes
`scripts/check_readme.sh` builds a fresh clone and a fresh venv and runs every README command. Viewer commands run with `--smoke`; long runs use reduced episode counts with the same flags.

| Shell | Result |
|---|---|
| clean `env -i` | **pass** (install 8 s with a warm pip cache, pytest 17 s, total about 3 min) |
| ROS 2 Jazzy sourced | **pass** (only the one-line ROS warning) |

Manual window checks (screenshots): `demo.py` sorts and narrates; `move_to.py --xyz 0.2 0.1 0.12` reaches the target to within 0.06 mm; `view_scene.py` renders the lab. All three also run under native Wayland, and all three exit cleanly via Quit or Ctrl+C.
