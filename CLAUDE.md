# Burgers — notes for Claude Code sessions

**Burgers** is a 6-DOF, 3D-printed, AI-assisted desktop arm. It picks light objects (≤ 200 g) within about 30 cm. The target use is **materials-lab sample handling**: moving metallographic mounts and steel coupons between a tray, an inspection fixture and PASS/FAIL bins.
- **Phase 3 (done):** the sim, collision model, kinematics, motion and a scripted sorting expert with a demo recorder. See `docs/phase3_report.md`.
- **Phase 4 (next):** domain randomisation, wrist-camera pose correction, a LeRobot dataset, ACT or diffusion policy.

## Repo layout
| Path | What |
|---|---|
| `arm6/` | CAD v2.2 and the Fusion export (URDF/MJCF, meshes, `selfcollision_map.json`). **Never edit anything in `arm6/`.** |
| `tools/make_sim_model.py` | Builds `sim/burgers.xml` from the export: servo model, CoACD collision hulls, finger boxes, mass allowance |
| `sim/` | `burgers.xml` (generated), `scene.xml` (bare arm), `lab.xml` (static lab-bench export), `assets/` (collision hulls, textures) |
| `burgers/` | Library: `params`, `paths`, `scene`, `kinematics`, `trajectory`, `robot`, `recorder`, `collision_check`, `servo_check`, `tasks/` |
| `scripts/` | CLIs: `build_scene.py`, `view_scene.py`, `validate_collision.py`, `render_cameras.py`, `run_sort.py` |
| `tests/` | pytest, one or more tests per milestone gate |
| `docs/` | `design_params.yaml` (**source of truth for all numbers**), Phase 1 design doc, `arm_model.py` (reference FK/IK), `PROGRESS.md` (resume point), reports, `media/` |
| `outputs/` | Generated videos, demos and stills. Gitignored. |

## Setup / run / test
```bash
source .venv/bin/activate          # use pip only inside the venv; ask before sudo or apt
pip install -e ".[dev]"
python scripts/demo.py             # live viewer: the expert sorts specimens
python scripts/move_to.py --pose home   # or --xyz 0.2 0.1 0.12 [--headless]
python scripts/view_scene.py       # viewer, jog joints with the Control sliders
python scripts/run_sort.py --episodes 50 --workers 8   # headless evaluation -> outputs/sort_summary.json
python scripts/run_sort.py --episodes 3 --video --record   # mp4s + demos (~220 MB/episode)
python tools/make_sim_model.py && python scripts/build_scene.py   # after a CAD re-export
python -m pytest -q                # all gates (30 tests, ~20 s)
scripts/check_readme.sh            # fresh clone + fresh venv, every README command
```
- **Rendering backend.** Do not export `MUJOCO_GL` globally. Every script calls `burgers.runtime` before importing mujoco: headless scripts default to EGL, and viewer scripts drop any offscreen backend and use GLFW. `tests/conftest.py` sets EGL.
- **ROS.** ROS Jazzy may be on `PYTHONPATH`. Its pytest plugins are disabled in `pyproject.toml`, and scripts print a one-line warning.
- **Viewer gotcha.** Don't set `visual.map.znear` below the default in the scene: with `znear = 0.005`, the interactive viewer showed an empty grey view when the model was passed in memory (`launch(m, d)` / `launch_passive`).
- **Any README change must pass `scripts/check_readme.sh`**, from a clean `env -i` shell and from a ROS-sourced shell.

## Model pipeline (rule)
The pipeline is CAD → Fusion export `arm6/description/urdf/arm6_mujoco.xml` → `tools/make_sim_model.py` → `sim/burgers.xml` → scene builder `burgers/scene.py` → `sim/lab.xml`.
- Never hand-edit the export or `sim/burgers.xml`.
- Sim-side changes go in the script or in scene code.

## Frames and conventions
- Z is up, and the bench top is z = 0. Zero pose = arm straight up ("candle").
- Pitch joints j2, j3 and j5 rotate about +Y; positive bends toward +X. Roll joints j1, j4 and j6 rotate about +Z.
- d1 = 0.110, a2 = 0.160, a3 = 0.150, d6 = 0.100 m. The wrist is spherical.
- The `tcp` body is mid finger-pad. Fingers slide along ±Y of link6.
- The fingertip extends 20.9 mm past the TCP.
- MuJoCo cameras look along their local −Z. `wrist_cam` is on link6 at (35, 0, 42) mm; image up = link6 −Y.
- **Sim-side model choices:** finger damping 200 N·s/m plus a stiff finger equality (rigid rack, about 45 mm/s closing). Feedforward in `BurgersSim.execute` (the servo lags without it). Gripper width = pad gap = 2·q_finger + 0.4 mm.

## Named poses (deg)
- home = [0, 15, 80, 0, 85, 0]: TCP at (190.8, 0, 151.5) mm, pointing down
- rest = [0, −30, 130, 0, 60, 0]
- zero = all 0

## Key numbers
See `docs/design_params.yaml`.
- **Limits:** j1/j4/j6 ±170°, j2 ±100°, j3 −110/+135°, j5 ±110°. Fingers 0–30 mm each.
- **Trajectory limits:** vmax [2, 2, 2, 3, 3, 3] rad/s, amax [5, 5, 5, 10, 10, 10] rad/s².
- **Stall torque:** J1, J4–J6 2.94; J2 8.82; J3 4.90 N·m.
- **Top-down pick band:** radius 120–307.5 mm. Payload 200 g at ≤ 300 mm. Gripper force 20 N in sim.

## Key APIs
- `BurgersSim()` builds the lab scene. Its methods:
  - `reset(key)`, `execute(traj, grip_width, allowed, on_step)`, `check_path(traj, allowed, grip_width, attached)`
  - `gripper_set(w)`, `render(cam)`, `contacts()`
- `Kinematics.default()`: `fk`, `ik`, `ik_all`, `topdown_ik(pos, yaw)`, `ik_dls`.
- `plan_joint` / `plan_waypoints` / `plan_cartesian_line` in `burgers.trajectory`.
- `randomize_episode` plus `SortExpert(sim, SortParams(...)).run_episode(setup)` in `burgers.tasks.sort_specimens`.
- `EpisodeRecorder` in `burgers.recorder`; schema in `docs/dataset_schema.md`.

## Commit rules
- Use conventional commits (`feat(sim): ...`), one or more per milestone, and push after each.
- Use the existing git user.
- **No Claude co-author:** no `Co-Authored-By` trailers, and no "Generated with Claude Code" lines in commits or PRs. `.claude/settings.json` disables attribution.
- **Commit only the important docs:**
  - commit: design params, Phase 1 design doc, `arm_model.py`, `PROGRESS.md`, reports, `media/`
  - don't commit: prompt files (`docs/PROMPT_*.md`), scratch notes, `outputs/`
- Never edit `arm6/`. Never change the kinematics or joint limits. Ask first if either seems necessary.
- Keep `docs/PROGRESS.md` updated after every milestone.
