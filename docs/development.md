# Development guide

How to work on the Burgers code base. For how the system fits together, read [architecture.md](architecture.md) first.

## Setup
```bash
git clone https://github.com/JaisalJain/burgers.git && cd burgers
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"          # package + pytest + ruff; the `burgers` command
```
Use pip only inside the venv. System packages (`apt`) are needed only for `python3-venv`, and for `libosmesa6` on machines without an NVIDIA/EGL driver.

## Repository layout
```
burgers/                Python package (see architecture.md for the layering rules)
  cli.py                `burgers` command: sim, demo, eval, record, build, validate, render
  runtime.py            rendering backend (EGL / GLFW), ROS check, offscreen renderer
  paths.py, params.py   repo paths; design parameters loaded from docs/design/design_params.yaml
  control/              kinematics.py (FK/IK), trajectory.py (profiles, Cartesian lines)
  model/                build.py (sim/burgers.xml from the CAD export), collision.py, servo.py
  world/                scene.py (lab world, SceneConfig), textures.py, render.py
  robot.py              BurgersSim: the simulated arm in the lab world
  recorder.py           30 Hz demonstration recorder (LeRobot-style npz)
  tasks/                sort_specimens.py (expert state machine), evaluate.py (batch runs)
  ui/                   console.py (persistent sim session), demo.py, live.py, narrate.py
sim/                    generated MJCF (burgers.xml, lab.xml), bare-arm scene.xml, assets/
arm6/                   CAD v2.2 and the Fusion export: never edited from this repo
tests/                  pytest suite: every Phase 3 gate plus the CLI, console and README
tools/check_readme.sh   fresh clone + fresh venv, runs every README command
docs/                   architecture, development, dataset, design inputs, reports, dev log
.github/workflows/      CI: lint + tests on every push
outputs/                run artefacts (gitignored)
```

## Everyday commands
| Task | Command | Time |
|---|---|---|
| Unit and gate tests | `python -m pytest -q` | about 35 s |
| Lint | `ruff check .` (auto-fix: `ruff check . --fix`) | < 1 s |
| Model checks with a readable report | `burgers validate` | about 10 s |
| Generated files up to date? | `burgers build --check` | about 2 s |
| README still runnable from scratch? | `tools/check_readme.sh` | about 4 min |
| Sorting regression (the M3 gate) | `burgers eval --episodes 50 --workers 8` | about 3 min |

## Model pipeline
After a CAD re-export (new files in `arm6/description/`):
```bash
burgers build                  # sim/burgers.xml, then sim/lab.xml
burgers validate               # collision recall/FP, servo step response, reachability
python -m pytest -q
git add sim/ && git commit -m "build(sim): regenerate from CAD vX.Y"
```
- **Collision hulls.** These come from a CoACD convex decomposition, which takes about 3.5 min. The results are cached in `sim/assets/collision/` with a manifest (source mesh SHA-256 plus parameters), so `burgers build` only redoes links whose mesh or parameters changed. `--recompute` forces it.
- **Determinism.** Generation is deterministic: `burgers build --check` and `tests/test_make_sim_model.py` fail if the committed files are stale.
- **Where changes go.**
  - Sim-side model changes (servo gains, contact parameters, mass allowance) go in `burgers/model/build.py`.
  - Scene changes go in `burgers/world/scene.py`.
  - Never edit the generated XML by hand.

## Tests
| File | Covers |
|---|---|
| `test_smoke.py` | the bare-arm scene loads; keyframes hold with 0 contacts |
| `test_collision_model.py` | self-collision vs the CAD map (recall ≥ 95 %, FP ≤ 5 %); named poses contact-free |
| `test_make_sim_model.py` | build idempotence; hulls, finger pads, mass allowance |
| `test_servo.py` | step response: overshoot ≤ 2 %, peak speed < no-load |
| `test_scene.py` | lab scene up to date, keyframes contact-free, cameras render, all targets reachable, wrist camera sees the fingertips |
| `test_kinematics.py` | FK vs MuJoCo over 2000 poses; IK round trip on every branch; singularity and DLS |
| `test_trajectory.py` | vmax/amax respected and synchronised; Cartesian lines straight |
| `test_execute.py` | 10-waypoint path at full limits: ≤ 1° RMS, ≤ 90 % stall; the path check rejects collisions |
| `test_sort.py` | fixed-seed episode sorts everything; retry → skip; gentle drop; recorder schema |
| `test_console.py`, `test_cli.py` | sim console commands and errors; CLI wiring and headless subcommands |
| `test_readme_snippet.py` | the README's Python example, verbatim |

The tests render offscreen with EGL (`tests/conftest.py`). CI uses OSMesa.

## Continuous integration
`.github/workflows/ci.yml` runs `ruff check` and the full test suite on Ubuntu 24.04, Python 3.12, with OSMesa rendering, on every push and pull request.

## Conventions
- **Layering:** imports point down the table in [architecture.md §2](architecture.md#2-package-layers). `import burgers` must not import MuJoCo.
- **Rendering backend:** never export `MUJOCO_GL` in instructions or code paths. `burgers.runtime` sets it per subcommand before MuJoCo is imported.
- **Style:** ruff (`pyproject.toml`) with a 120-character line limit. Type hints and docstrings on public functions; small modules.
- **Units:** SI inside the code (m, rad, kg, s). Millimetres and degrees only in user-facing text and the design yaml.
- **Paths:** always via `burgers.paths`; no absolute paths.
- **Hard limits:** never edit `arm6/`, the kinematics or the joint limits. These are CAD decisions; raise them as an issue first.
- **Commits:**
  - Conventional commits (`feat(task): …`, `fix(sim): …`, `docs: …`).
  - **No `Co-Authored-By` trailers and no "Generated with …" lines.**
  - Commit only the important docs (design inputs, reports, guides, media), never `outputs/` or prompt and scratch files.
- **Versioning:** `burgers/__init__.py` `__version__` and `pyproject.toml` `version` move together.

## Known gotchas
- **`visual.map.znear`:** don't set it below the default in the scene. With `0.005`, the interactive viewer showed an empty grey view for models passed in memory.
- **Passive-viewer shutdown:** MuJoCo 3.14's passive viewer segfaults during interpreter shutdown after being closed from code. Viewer commands therefore end with `runtime.hard_exit()`.
- **ROS 2 sourced:** its pytest plugins are disabled in `pyproject.toml`, and its packages make pip print harmless resolver errors. Scripts print a one-line warning.
- **Wayland:** GLFW opens a native Wayland window. X11 tools (`xdotool`, `x11grab`) can't see it; set `PYGLFW_LIBRARY_VARIANT=x11` when you need to screenshot or automate the viewer.
