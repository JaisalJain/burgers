# Burgers — notes for Claude Code sessions

**Burgers** is a 6-DOF, 3D-printed, AI-assisted desktop arm. It picks light objects (≤ 200 g) within about 30 cm. The target use is **materials-lab sample handling**: moving metallographic mounts and steel coupons between a tray, an inspection fixture and PASS/FAIL bins. The current phase builds the sim, kinematics, motion and a scripted expert. Phase 4 trains a policy (LeRobot, ACT or diffusion) from demos.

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
pip install -e .[dev]
export MUJOCO_GL=egl               # offscreen rendering (RTX 5060)
python tools/make_sim_model.py     # regenerate sim/burgers.xml (idempotent; hulls cached)
python scripts/build_scene.py      # regenerate sim/lab.xml
python scripts/view_scene.py       # viewer on the lab scene
python scripts/run_sort.py --episodes 5 --video
python -m pytest                   # all gates
```
ROS Jazzy is on `PYTHONPATH` through the shell profile. Its pytest plugins are disabled in `pyproject.toml`.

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
- MuJoCo cameras look along their local −Z.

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

## Commit rules
- Use conventional commits (`feat(sim): ...`), one or more per milestone, and push after each.
- Use the existing git user.
- **No Claude co-author:** no `Co-Authored-By` trailers, and no "Generated with Claude Code" lines in commits or PRs. `.claude/settings.json` disables attribution.
- **Commit only the important docs:**
  - commit: design params, Phase 1 design doc, `arm_model.py`, `PROGRESS.md`, reports, `media/`
  - don't commit: prompt files (`docs/PROMPT_*.md`), scratch notes, `outputs/`
- Never edit `arm6/`. Never change the kinematics or joint limits. Ask first if either seems necessary.
- Keep `docs/PROGRESS.md` updated after every milestone.
