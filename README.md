# Burgers: 6-DOF 3D-printed AI-assisted arm

Burgers is a desktop robot arm for materials-lab sample handling: it moves metallographic mounts and steel coupons between a tray, an inspection fixture and PASS/FAIL bins. This repo holds the CAD export, a tuned MuJoCo simulation, kinematics and motion, and a scripted expert that does the whole task.

![sorting demo: front camera | wrist camera](docs/media/sort_demo.gif)

## Requirements
- **OS and Python:** Ubuntu 24.04 with Python 3.12 (the system `python3`).
- **System packages:** `sudo apt install python3-venv git`
- **Desktop session** (X11 or Wayland) for the viewer windows. Everything else also runs headless.
- **Offscreen rendering** (camera images, videos, some tests) needs an NVIDIA driver for EGL. Without a GPU, use OSMesa: `sudo apt install libosmesa6` and set `MUJOCO_GL=osmesa`.
- **Disk:** about 0.5 GB for the virtual environment. Recording demonstration data needs much more (see below).

## Install
```bash
git clone https://github.com/JaisalJain/burgers.git
cd burgers
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
```
Downloading the packages (MuJoCo, NumPy, SciPy, CoACD, …) takes 1–3 min on a first install.

Verify the install (about 20 s):
```bash
python -m pytest -q
```
You should see `30 passed`. Every later command assumes you are in the `burgers` folder with the venv active (`source .venv/bin/activate`).

## Run the robot
### a. Watch it sort specimens
```bash
python scripts/demo.py
```
A viewer window opens on the lab bench. The arm sorts the specimens in real time: it picks each one from the tray, places it on the inspection fixture, inspects it with the wrist camera, and drops it into the PASS or FAIL bin. The terminal narrates each step, for example `pick mount M1 (PASS) from tray_m4 → fixture → inspect → regrasp → PASS bin [12.6 s]`.

One specimen takes about 13 s and an episode (6–8 specimens) about 100 s. A new randomised episode then starts; close the window (or press Ctrl+C) to stop.

Options:
- `--speed 2`: twice as fast
- `--specimens 2`: fewer specimens per episode
- `--episodes 1`: stop after one episode
- `--seed 5`: a different tray layout

Mouse controls: left-drag rotates the view, right-drag pans, scroll zooms.

### b. Move it to a pose
```bash
python scripts/move_to.py --pose home              # also: rest, zero (arm straight up)
python scripts/move_to.py --xyz 0.2 0.1 0.12       # TCP target in metres, gripper pointing down
```
The window shows the move. The terminal prints the joint angles and where the gripper ended up (error < 0.1 mm). Close the window to exit.

Top-down targets must be 0.12–0.31 m from the base axis. Add `--headless` to run without a window.

### c. Explore the scene and jog joints by hand
```bash
python scripts/view_scene.py
```
The arm starts at the home pose and the simulation runs live.
- **Move joints:** in the right-hand panel, open **Control** and drag `a_j1` … `a_j6` to set joint targets (radians). `a_grip` opens the gripper (metres per finger, 0–0.03).
- **Jump to a named pose:** left panel, **Simulation → Key**: set 0 (home) or 1 (rest), then click **Load key**.
- **Grab objects:** double-click a body to select it, then Ctrl + right-drag to push it.

### d. Drive it from Python
```python
import numpy as np
from burgers.robot import BurgersSim
from burgers.trajectory import plan_joint

sim = BurgersSim()                    # lab scene: arm, tray, fixture, bins, specimens
sim.reset("home")                     # start at the home keyframe
target = np.array([0.20, 0.10, 0.12]) # TCP target [m]; bench top is z = 0
q, _ = sim.kin.topdown_ik(target, yaw=0.0)            # gripper pointing straight down
sim.execute(plan_joint(sim.q, q), settle=0.3)         # time-optimal move on the servo model
sim.gripper_close()                   # force-limited (20 N)
sim.settle(0.5)
pos, R = sim.tcp_pose()
print("TCP [mm]:", np.round(pos * 1000, 1), " gripper [mm]:", round(sim.gripper_width * 1000, 1))
```
This prints `TCP [mm]: [200. 100. 120.]  gripper [mm]: 0.4`. The same code runs in `tests/test_readme_snippet.py`. For more, see `burgers/robot.py` (`BurgersSim`), `burgers/kinematics.py` and `burgers/tasks/sort_specimens.py`.

## Evaluate (headless)
```bash
python scripts/run_sort.py                           # 1 episode, about 15 s
python scripts/run_sort.py --episodes 50 --workers 8 # about 3 min on 8 cores
```
The summary prints in the terminal, and full per-episode details go to `outputs/sort_summary.json`.

| Metric | Meaning |
|---|---|
| Sorted correctly | specimens that ended up in the bin matching their label (Phase 3 gate: ≥ 90 %; currently 100 %) |
| Unintended collisions | any arm contact other than the fingers touching the specimen being handled (should be 0) |
| Max torque / stall | highest joint torque as a fraction of the servo's stall torque (must stay ≤ 0.90) |
| Mean cycle time | simulated seconds per specimen, from tray to bin |
| Failures by stage | where things went wrong (grasp, place, …), plus the number of retries |

## Generate demonstration data (Phase 4)
```bash
python scripts/run_sort.py --episodes 3 --video --record
```
- **Videos:** `outputs/sort_ep000N.mp4`, front and wrist camera side by side, about 30 MB each. Videos cover the first 3 episodes by default (`--video-episodes N` to change).
- **Demonstrations:** `outputs/demos/episode_000N.npz`. These hold 30 Hz robot state, actions and 320×240 front/wrist images.

> ⚠️ Each recorded episode is about **220 MB** and takes about 60 s to produce. Use `--img 160 120` for smaller images.

The file format and how to convert it to a LeRobot dataset are in [`docs/dataset_schema.md`](docs/dataset_schema.md).

## After a CAD re-export
When `arm6/` is re-exported from Fusion, regenerate the simulation and check it:
```bash
python tools/make_sim_model.py     # sim/burgers.xml (collision hulls are re-decomposed only if meshes changed, ~3.5 min)
python scripts/build_scene.py      # sim/lab.xml
python -m pytest -q
```
`sim/burgers.xml` and `sim/lab.xml` are generated files: never edit them by hand. Change `tools/make_sim_model.py` or `burgers/scene.py` instead.

## Repository layout
| Path | What |
|---|---|
| `scripts/` | Things you run: `demo.py`, `move_to.py`, `view_scene.py`, `run_sort.py`, `build_scene.py`, `render_cameras.py`, `validate_collision.py` |
| `burgers/` | The Python package: `robot` (`BurgersSim`), `kinematics`, `trajectory`, `scene` (lab builder), `tasks/sort_specimens`, `recorder` |
| `sim/` | Generated MuJoCo models (`burgers.xml` arm, `lab.xml` lab scene) and assets |
| `tools/` | `make_sim_model.py` (builds the sim arm from the CAD export), `step_test.py` |
| `arm6/` | CAD v2.2 and the Fusion export. Never edited by the sim. |
| `docs/` | Design parameters, reports, dataset schema, media |
| `tests/` | `pytest` suite, covering every Phase 3 gate |

## Troubleshooting
| Symptom | Fix |
|---|---|
| `python3 -m venv .venv` fails: `ensurepip is not available` | `sudo apt install python3-venv`, then delete `.venv` and recreate it |
| zsh: `no matches found: .[dev]` | Quote it: `pip install -e ".[dev]"` |
| pip prints `ERROR: pip's dependency resolver … generate-parameter-library-py …` | Harmless if the last line says `Successfully installed`. ROS 2 is sourced and pip is listing ROS's own packages; use a terminal without ROS, or `unset PYTHONPATH` first. |
| `warning: ROS is sourced …` when a script starts | Informational only; Burgers does not need ROS. To silence it, `unset PYTHONPATH` or use a terminal without ROS sourced. |
| `error: no display found` / `could not initialize GLFW` | The viewer needs a desktop session. Over SSH, use the headless commands (`run_sort.py`, `move_to.py --headless`). With `sudo` or `env -i`, keep `DISPLAY`, `WAYLAND_DISPLAY` and `XAUTHORITY`. |
| `offscreen rendering failed …` (EGL) | No NVIDIA/EGL driver: `sudo apt install libosmesa6` and prefix the command with `MUJOCO_GL=osmesa` |
| Viewer opened but the 3D view stayed empty grey (older versions) | Fixed: `git pull`, then `python scripts/build_scene.py` |
| `ModuleNotFoundError: burgers` | The venv is not active: `source .venv/bin/activate` (and `pip install -e ".[dev]"` once) |

## Docs
- [`docs/phase3_report.md`](docs/phase3_report.md): what was built, gate results, sim model details, sim-to-real risks, Phase 4 plan
- [`docs/PROGRESS.md`](docs/PROGRESS.md): detailed development log
- [`docs/design_params.yaml`](docs/design_params.yaml): all design numbers (the source of truth)
- [`docs/dataset_schema.md`](docs/dataset_schema.md): demonstration data format
