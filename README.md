# Burgers: 6-DOF 3D-printed AI-assisted arm

Burgers is a desktop arm for **materials-lab sample handling**. It picks light objects (≤ 200 g) within 30 cm. The repo holds the CAD export, a tuned MuJoCo model, a lab-bench scene, kinematics and motion, and a scripted expert that sorts metallographic specimens. That expert generates demonstrations for training a policy in Phase 4.

![sorting demo: front camera | wrist camera](docs/media/sort_demo.gif)

![lab bench scene](docs/media/scene_overview.png)

## Quick start (Ubuntu 24.04)
```bash
cd ~/burgers
python3 -m venv .venv && source .venv/bin/activate
pip install -e .[dev]
export MUJOCO_GL=egl                       # offscreen rendering

python scripts/view_scene.py               # interactive viewer on the lab bench (sim/lab.xml)
python scripts/run_sort.py --episodes 3 --video --record   # mp4s + demos in outputs/
python scripts/run_sort.py --episodes 50 --workers 8      # metrics only -> outputs/sort_summary.json
python -m pytest                           # all milestone gates
```
In the viewer, use **Simulation → Key** (0 = home, 1 = rest) → **Load key**, then move the **Control** sliders.

## Layout
| Path | What |
|---|---|
| `arm6/` | CAD v2.2 bundle: `cad/`, `description/` (exported URDF/MJCF, meshes, `selfcollision_map.json`), `fusion_scripts/`, `renders/`. Never edited by the sim. |
| `tools/make_sim_model.py` | Builds **generated** `sim/burgers.xml` from the export: servo model, CoACD collision hulls, finger pad boxes, 60 g mass allowance, wrist camera. Rerun after every CAD re-export. |
| `burgers/` | Python package: `scene` (MjSpec lab-bench builder, `SceneConfig`), `kinematics`, `trajectory`, `robot` (`BurgersSim`), `recorder`, `tasks/sort_specimens`, `collision_check`, `servo_check` |
| `scripts/` | `view_scene`, `build_scene`, `render_cameras`, `validate_collision`, `run_sort` |
| `sim/` | `burgers.xml` (generated arm), `scene.xml` (bare arm), `lab.xml` (lab scene export), `assets/` (collision hulls, textures) |
| `docs/` | `design_params.yaml` (source of truth), Phase 1 design, `PROGRESS.md`, `phase3_report.md`, `dataset_schema.md`, `media/` |

## Pipeline
CAD → Fusion export (`arm6/description/urdf/arm6_mujoco.xml`) → `tools/make_sim_model.py` → `sim/burgers.xml` → `burgers/scene.py` → `sim/lab.xml`. Never hand-edit the generated files.

## Sim model highlights
- **Servo model.** kp reaches stall torque at 5° of error. Joint damping is the back-EMF torque-speed line, kv is set for ζ 0.9, and gravity compensation is routed through the actuators. The step response has no overshoot and peak speeds stay under no-load.
- **Collision model.** Up to 16 CoACD hulls per link, validated against the Fusion B-rep map: recall 100 %, false positives 0.25 %.
- **Gripper.** 20 N force limit. The fingers close at about 45 mm/s, like the real STS servo, and are rigidly coupled like the rack.
- **Motion.** Closed-form IK (all branches) with a DLS fallback, synchronised trapezoid profiles at vmax/amax, Cartesian lines, servo feedforward. Tracking is ≤ 0.05° RMS at the full trajectory limits.

See [`docs/phase3_report.md`](docs/phase3_report.md) for the gate results and the Phase 4 plan.
