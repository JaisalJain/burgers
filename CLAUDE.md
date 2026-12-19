# Burgers — notes for Claude Code sessions

**Burgers** is a 6-DOF, 3D-printed, AI-assisted desktop arm for **materials-lab sample handling**: it moves metallographic mounts and steel coupons between a tray, an inspection fixture and PASS/FAIL bins.
- **Phase 3 (done):** sim, collision model, kinematics, motion, the scripted sorting expert and the demo recorder. See `docs/reports/phase3_report.md`.
- **Phase 4 (next):** domain randomisation, wrist-camera pose correction, recorded demonstrations → LeRobot → ACT or diffusion policy. Recording (`burgers record`) is central to Phase 4: keep it.

**Read first:** `docs/architecture.md` (layers, control loop, state machine, threading) and `docs/development.md` (workflow, conventions, gotchas). The resume log is `docs/dev/progress.md`.

## Layout
- `burgers/`: the package, layered.
  - `control` (NumPy/SciPy only, no MuJoCo) → `model` / `world` → `robot` (`BurgersSim`) → `tasks` / `recorder` → `ui` → `cli`.
  - Imports point downward only. `import burgers` must not import MuJoCo.
- `sim/`: generated `burgers.xml` and `lab.xml`, the bare-arm `scene.xml`, and `assets/` (CoACD hulls, textures).
- `arm6/`: CAD and the Fusion export. **Never edit.**
- `docs/`:
  - `architecture.md`, `development.md`, `dataset.md`
  - `design/` (**`design_params.yaml` is the source of truth**, read by `burgers.params`)
  - `reports/`, `dev/`, `media/`
- Elsewhere: `tests/`, `tools/check_readme.sh`, `.github/workflows/ci.yml`, and `outputs/` (gitignored).

## Commands
```bash
source .venv/bin/activate && pip install -e ".[dev]"   # pip only inside the venv; ask before sudo/apt
burgers sim                 # one window, many commands (home, move X Y Z, line, jog, open/close, sort N, view …)
burgers sim --headless -c "home; move 0.2 0.1 0.12" --exit   # same console without a window (tests, SSH)
burgers demo                # expert sorts randomised trays in the viewer
burgers eval --episodes 50 --workers 8   # M3 gate metrics -> outputs/sort_summary.json
burgers record --episodes N              # demonstrations (~220 MB/episode at 320x240)
burgers build [--check]     # regenerate sim/*.xml after a CAD re-export (deterministic, CoACD cached)
burgers validate            # collision vs CAD, servo step, reachability
python -m pytest -q && ruff check .      # 40 tests (~40 s) + lint; CI runs both
tools/check_readme.sh       # fresh clone + venv, every README command; required for README changes
```

## Rules
- **Pipeline:** CAD export → `burgers/model/build.py` → `sim/burgers.xml` → `burgers/world/scene.py` → lab world (and the `sim/lab.xml` export). Never hand-edit generated XML.
- **Hard limits:** never edit `arm6/`, the kinematics or the joint limits. Ask first if one of them seems necessary.
- **Rendering:** never export `MUJOCO_GL` in docs or code. `burgers.runtime` sets it per subcommand (EGL headless, GLFW for the viewer). Tests use EGL (`tests/conftest.py`); CI uses OSMesa.
- **Viewer gotchas:**
  - Don't set `visual.map.znear` below the default: the viewer showed an empty view.
  - Passive-viewer commands end with `runtime.hard_exit()`: MuJoCo 3.14 segfaults at interpreter shutdown after a programmatic close.
- **ROS Jazzy may be on `PYTHONPATH`:** its pytest plugins are disabled in `pyproject.toml`, and the CLI prints a one-line warning.
- **Commits:**
  - Conventional commits; push after each milestone; use the existing git user.
  - **No `Co-Authored-By` trailers and no "Generated with Claude Code" lines.** `.claude/settings.json` disables attribution.
  - Commit only the important docs, never `outputs/`, `docs/PROMPT_*.md` or scratch notes.
- **Progress log:** keep `docs/dev/progress.md` updated after every milestone.
- **README changes** must pass `tools/check_readme.sh`, from a clean `env -i` shell and from a ROS-sourced shell.

## Frames and key numbers
See `docs/design/design_params.yaml`.
- **Frames:** Z up; the bench top is z = 0; zero pose = arm straight up.
- **Joint axes:** pitch j2, j3, j5 about +Y (positive bends toward +X); roll j1, j4, j6 about +Z.
- **Link lengths:** d1 0.110, a2 0.160, a3 0.150, d6 0.100 m; spherical wrist.
- **TCP:** mid finger-pad; the fingertips extend 20.9 mm further. Fingers slide along ±Y of link6.
- **Wrist camera:** `wrist_cam` on link6 at (35, 0, 42) mm, set by `WRIST_CAM` in `burgers/model/build.py`. This deliberately differs from the yaml's 45 ± 3 mm estimate (`ArmParams.wrist_cam_pos`): at 45 mm the fingertips fall outside the image. MuJoCo cameras look along local −Z.
- **Named poses (deg):** home [0, 15, 80, 0, 85, 0], with the TCP at (190.8, 0, 151.5) mm pointing down; rest [0, −30, 130, 0, 60, 0]; zero.
- **Limits:**
  - joints: j1/j4/j6 ±170°, j2 ±100°, j3 −110/+135°, j5 ±110°
  - trajectories: vmax [2, 2, 2, 3, 3, 3] rad/s, amax [5, 5, 5, 10, 10, 10] rad/s²
  - stall torque: J1, J4–J6 2.94; J2 8.82; J3 4.90 N·m
  - top-down band: radius 120–307.5 mm; gripper force 20 N in sim
- **Sim choices:**
  - servo feedforward in `BurgersSim.execute`
  - finger damping 200 N·s/m plus a stiff finger equality (about 45 mm/s closing)
  - gripper width = 2·q_finger + 0.4 mm
  - gentle bin drop (lower into the bin, open 3 mm per side, camera facing the bin centre)
