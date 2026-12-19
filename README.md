# Burgers

[![CI](https://github.com/JaisalJain/burgers/actions/workflows/ci.yml/badge.svg)](https://github.com/JaisalJain/burgers/actions/workflows/ci.yml)

**A 6-DOF, 3D-printed desktop robot arm for materials-lab sample handling.** This repository holds the arm's CAD export, a validated MuJoCo simulation of the arm in a lab-bench world, the kinematics and motion stack, and a scripted expert that sorts metallographic specimens: it picks each one from a tray, inspects it under a wrist camera, and places it in a PASS or FAIL bin. The expert's demonstrations are the training data for the learned policy in Phase 4.

![The arm sorting specimens: front camera | wrist camera](docs/media/sort_demo.gif)

| | |
|---|---|
| **Arm** | 6R with a spherical wrist; reach about 0.46 m; 200 g payload; Feetech STS servos; 0–60 mm parallel gripper |
| **Simulation** | MuJoCo 3, 500 Hz. Servo model with back-EMF and stall limits; collision model validated against CAD (recall 100 %, false positives 0.25 %). |
| **Motion** | Closed-form IK (all branches) with a DLS fallback; time-optimal synchronised profiles; Cartesian lines; ≤ 0.05° RMS tracking |
| **Task** | Tray → inspection fixture → PASS/FAIL bin, with grasp verification, retry and gentle placement. 718/718 specimens sorted over 100 randomised episodes with 0 unintended collisions. |

## Contents
[Quick start](#quick-start) · [Interactive simulator](#interactive-simulator) · [Watch the task](#watch-the-task) · [Python API](#python-api) · [Evaluation](#evaluation) · [Recording demonstrations](#recording-demonstrations) · [Command reference](#command-reference) · [Architecture](#architecture) · [Development](#development) · [Troubleshooting](#troubleshooting) · [Roadmap](#roadmap) · [License](#license)

## Quick start
**Requirements:**
- Ubuntu 24.04, Python 3.12, `sudo apt install python3-venv git`
- a desktop session for the viewer
- an NVIDIA driver for offscreen rendering (or `libosmesa6`; see [Troubleshooting](#troubleshooting))
- about 0.5 GB of disk

```bash
git clone https://github.com/JaisalJain/burgers.git
cd burgers
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"            # 1–3 min on first install; provides the `burgers` command
python -m pytest -q                # about 40 s; expect "40 passed"
```
In every new terminal, run `source .venv/bin/activate` from the `burgers` folder first.

## Interactive simulator
```bash
burgers sim
```
This opens the lab world once and gives you a prompt. Every command runs in the same window, and the arm holds its pose between commands, as the real servos would.

```text
burgers> rest
rest: 0.84 s, TCP (101.9, -0.0, 128.5) mm, error 0.02 mm
burgers> home
home: 0.84 s, TCP (190.9, -0.0, 151.5) mm, error 0.04 mm
burgers> move 0.2 0.1 0.12
move to (0.200, 0.100, 0.120): 0.61 s, TCP (200.0, 100.0, 120.0) mm, error 0.07 mm
burgers> open; line 0.2 0.1 0.08; close
gripper 59.7 mm
line to (0.200, 0.100, 0.080): 0.65 s, TCP (200.0, 100.0, 80.0) mm, error 0.04 mm
gripper 0.7 mm
burgers> view wrist
camera: wrist
burgers> sort 2
  pick mount M1 (PASS) from tray_m1 → fixture → inspect → regrasp → PASS bin  [14.1 s]
  pick mount M2 (FAIL) from tray_m2 → fixture → inspect → regrasp → FAIL bin  [15.6 s]
sorted 2/2 correctly, 0 unintended collisions; 6 left on the tray
burgers> quit
```

| Command | Does |
|---|---|
| `home` · `rest` · `zero` | move to a named pose (`zero` = arm straight up) |
| `move X Y Z [YAW]` | TCP to (X, Y, Z) in metres with the gripper pointing down; optional finger yaw in degrees. The bench top is z = 0; reachable radius is 0.12–0.31 m from the base. |
| `line X Y Z [YAW]` | the same, along a straight Cartesian line |
| `joints J1 … J6` | absolute joint angles in degrees |
| `jog JOINT DEG` | move one joint, e.g. `jog j1 30` |
| `open [MM]` · `close` · `grip MM` | gripper opening (0–60 mm); closing is force-limited to 20 N |
| `sort [N]` | the expert sorts N (default: all) specimens still on the tray |
| `shuffle [SEED]` · `reset` | a new random tray, or the default world |
| `view free\|front\|top\|wrist` | viewer camera |
| `status` · `speed X` · `help` · `quit` | state readout · playback speed · help · exit |

Session controls:
- **Several commands on one line:** separate them with `;`.
- **Ctrl+C** cancels a running command and the arm holds its pose. Exit with `quit`, Ctrl+D, or by closing the window.
- **Mouse in the viewer:** left-drag rotates, right-drag pans, scroll zooms. Tab / Shift+Tab show the viewer's side panels.
- **Run commands first:** `burgers sim -c "home; move 0.2 0.1 0.12"` runs them, then gives you the prompt (add `--exit` to quit afterwards).
- **No window:** `burgers sim --headless` works the same over SSH and in scripts.

## Watch the task
```bash
burgers demo                       # loops randomised episodes until you close the window
burgers demo --speed 2 --specimens 3 --episodes 1
```
The terminal narrates each specimen. One specimen takes about 15 s and a 6–8 specimen episode about 105 s, both in real time.

## Python API
```python
import numpy as np
from burgers.control.trajectory import plan_joint
from burgers.robot import BurgersSim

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
This prints `TCP [mm]: [200. 100. 120.]  gripper [mm]: 0.4`; the snippet runs verbatim in `tests/test_readme_snippet.py`.
- **More APIs:** `BurgersSim.check_path` (collision sweep), `plan_cartesian_line`, and the sorting expert in `burgers.tasks.sort_specimens`.
- **Module map:** see the [architecture](docs/architecture.md).

## Evaluation
```bash
burgers eval                                   # 1 episode, about 15 s
burgers eval --episodes 50 --workers 8         # the Phase 3 gate, about 3 min on 8 cores
burgers eval --episodes 20 --obs-noise-mm 2    # robustness to perception error
```
Results print in the terminal; the per-episode details go to `outputs/sort_summary.json`. Add `--video [N]` for mp4s of the first N episodes (front and wrist camera side by side).

| Metric | Meaning | Gate | Current |
|---|---|---|---|
| Sorted correctly | specimens that ended up in the bin matching their label | ≥ 90 % | 100 % |
| Unintended collisions | any arm contact other than the fingers touching the specimen being handled | 0 | 0 |
| Max torque / stall | highest joint torque as a fraction of the servo's stall torque | ≤ 0.90 | 0.75 |
| Mean cycle time | simulated seconds per specimen, tray to bin | — | 14.9 s |

## Recording demonstrations
Demonstrations are the Phase 4 training data:
- 30 Hz joint state, joint-target actions, and front and wrist images
- a task string and a success flag

They are stored as LeRobot-style `.npz` files.

```bash
burgers record --episodes 20 --workers 4       # outputs/demos/episode_0000.npz …
burgers record --episodes 5 --img 160 120      # smaller images
```
> ⚠️ Each 320×240 episode is about **220 MB** and takes about 60 s on one core.

The format and the LeRobot conversion are described in [docs/dataset.md](docs/dataset.md).

## Command reference
| Command | Purpose |
|---|---|
| `burgers sim` | interactive simulator: one window, many commands (`--headless`, `-c`, `--exit`, `--speed`) |
| `burgers demo` | watch the expert sort randomised trays (`--seed`, `--specimens`, `--speed`, `--episodes`) |
| `burgers eval` | headless task evaluation (`--episodes`, `--workers`, `--seed`, `--video`, `--obs-noise-mm`) |
| `burgers record` | record demonstrations (`--episodes`, `--workers`, `--img`, `--video`) |
| `burgers build` | regenerate `sim/burgers.xml` and `sim/lab.xml` after a CAD re-export (`--check`, `--recompute`) |
| `burgers validate` | collision model vs CAD, servo step response, reachability of every task target |
| `burgers render` | camera stills of the lab to `outputs/` (`--docs` refreshes `docs/media`) |

`burgers <command> --help` lists every option, and `python -m burgers` is equivalent to `burgers`.

## Architecture
```mermaid
flowchart LR
    CAD["CAD export<br/>arm6/"] -->|burgers build| M["sim/burgers.xml<br/>servo + collision model"]
    M --> W["Lab world<br/>burgers.world"]
    W --> S["BurgersSim<br/>burgers.robot"]
    C["Kinematics + trajectories<br/>burgers.control"] --> S
    S --> T["Sorting expert, evaluation,<br/>recorder · burgers.tasks"]
    T --> U["burgers sim · demo · eval · record"]
```
The full description is in [docs/architecture.md](docs/architecture.md): package layers, the 500 Hz control loop with servo feedforward, the sorting state machine, the sim-session threading model, data products and extension points.

```text
burgers/      control/ (kinematics, trajectory) · model/ (sim build, validation) · world/ (lab scene)
              robot.py (BurgersSim) · tasks/ (sorting, evaluation) · recorder.py · ui/ (sim console, demo) · cli.py
sim/          generated MuJoCo models + assets        arm6/   CAD and Fusion export (never edited)
tests/        pytest suite                            docs/   architecture, development, dataset, design, reports
tools/        check_readme.sh                         outputs/ run artefacts (gitignored)
```

## Development
Contributor workflow, conventions, the model pipeline and the test map are in [docs/development.md](docs/development.md). In short:
```bash
python -m pytest -q && ruff check .            # tests + lint (also run by CI on every push)
burgers build && burgers validate              # after a CAD re-export
tools/check_readme.sh                          # README commands from a fresh clone
```

## Troubleshooting
| Symptom | Fix |
|---|---|
| `python3 -m venv .venv` fails: `ensurepip is not available` | `sudo apt install python3-venv`, then delete `.venv` and recreate it |
| zsh: `no matches found: .[dev]` | Quote it: `pip install -e ".[dev]"` |
| `burgers: command not found` | Activate the venv (`source .venv/bin/activate`), and run `pip install -e ".[dev]"` once |
| pip prints `ERROR: pip's dependency resolver … generate-parameter-library-py …` | Harmless if the last line says `Successfully installed`. ROS 2 is sourced and pip is listing ROS's packages; use a terminal without ROS, or `unset PYTHONPATH`. |
| `warning: ROS is sourced …` | Informational; Burgers does not need ROS |
| `error: no display found` / `could not initialize GLFW` | The viewer needs a desktop session. Over SSH, use `burgers sim --headless` or `burgers eval`. |
| `offscreen rendering failed …` | No NVIDIA/EGL driver: `sudo apt install libosmesa6` and prefix the command with `MUJOCO_GL=osmesa` |
| `unreachable with the gripper pointing down` | Keep the target 0.12–0.31 m from the base axis (`move 0.2 0 0.1` is a safe start) |

## Roadmap
| Phase | Status | Scope |
|---|---|---|
| 1. Physics study | done | architecture, link lengths, actuator selection: [design doc](docs/design/phase1_physics_design.md) |
| 2. CAD | done (v2.2) | Fusion 360 model, export, self-collision map: `arm6/` |
| 3. Simulation and scripted task | done | this repository: [Phase 3 report](docs/reports/phase3_report.md) |
| 4. Learning | next | domain randomisation, wrist-camera pose correction, demonstrations → LeRobot → ACT / diffusion policy, then the real arm |

**Documentation index:** [docs/README.md](docs/README.md).

## License
Released under the [MIT License](LICENSE).
