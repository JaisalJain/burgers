# Phase 3 progress (MuJoCo sim on Ubuntu)

_Started 2026-10-04. This is the resume point: what was built, gate numbers, decisions and open issues, per milestone._

## 3.0 Servo model (done before the Phase 3 run)
**Cause.** The export had placeholder gains: kp 20, damping 0.05, no kv, armature 0.01. The joints were badly underdamped:
- 40–90 % overshoot and about 22 oscillations
- peak speeds of 13–17 rad/s, against servo limits of 4–8 rad/s

**Fix.** `tools/make_sim_model.py` now builds `sim/burgers.xml` from the untouched export:

| Setting | Value |
|---|---|
| kp | stall torque at 5° error: J1/J4–J6 33.7, J2 101, J3 56 N·m/rad |
| joint damping | stall / no-load speed (back-EMF line): J1/J4–J6 0.62, J2 2.24, J3 0.62 |
| actuator kv | ζ 0.9 at worst-case inertia |
| armature | 0.02 (J2 0.08), estimate |
| frictionloss | 0.02–0.10, estimate |
| gravity | `gravcomp=1` plus `actuatorgravcomp`, emulating the servo's integral action; it counts against the torque limit |
| gripper | ±20 N force limit, kp 2000, kv 40 |
| solver | timestep 0.002, implicitfast |

**Result:**
- Overshoot ≤ 0.1 %; 2 % settling in 0.19–0.38 s.
- Peak speeds stay under no-load (J2 3.7 vs 3.94; J3 6.3 vs 7.87; J1/J5 4.5 vs 4.72 rad/s).
- home and rest hold with 0 drift and 0 contacts.

**Still to identify on hardware:** armature, frictionloss, and the real servo P gain.

---

## M0: repo and tooling ✅
**Built:**
- `.gitignore`
- the `burgers/` package (`paths`, `params` loading `docs/design_params.yaml`), `pyproject.toml` (`pip install -e .[dev]`)
- `CLAUDE.md`
- `.claude/settings.json` with attribution disabled (`attribution.commit/pr = ""` plus the legacy `includeCoAuthoredBy: false`)
- `tests/test_smoke.py`
- the GitHub repo `JaisalJain/burgers`

**Decisions:**
- **History rewrite.** The initial commit had tracked `.venv/` (9,307 files, about 64 MB) and `MUJOCO_LOG.TXT`. With the user's approval, it was amended before the first push to drop them, and the pack fell from 64.5 MB to 8.3 MB. `MUJOCO_LOG.TXT` was deleted.
- **ROS pytest plugins.** ROS Jazzy is on `PYTHONPATH` and its pytest plugins fail to import, so `pyproject.toml` disables them with `-p no:...`.
- **Docs.** `docs/PROMPT_*.md` and the old `04-phase3-progress.md`, now folded in above, are gitignored.

**Gate:**

| Check | Result |
|---|---|
| `git status` clean after commit | ✅ |
| GitHub repo exists | ✅ |
| `pytest`: scene loads; home and rest hold (< 0.01°) with 0 contacts | ✅ 3 passed |

---

## M1: lab bench, cameras, collision model ✅
**Built:**
- **`tools/make_sim_model.py`, extended.**
  - CoACD decomposition, with hulls cached in `sim/assets/collision/` (112 hulls, 16 per link, 2.7 MB). `manifest.json` stores the source SHA-256 and the parameters; CoACD reruns only on change (about 3.5 min). A cached run takes 0.25 s.
  - Finger plate and TPU pad boxes. Pads use friction 1.0, condim 4, solref 0.004, solimp 0.95/0.99, priority 1.
  - Elliptic cone with impratio 10, for grasp stability.
  - `EXTRA_MASS_G = 60` spread proportionally over the moving links: 909 → 969 g, with mass and inertia scaled ×1.066. kv recomputed: J1 2.14, J2 4.28, J3 1.81, J4–J6 0.86–0.89.
  - `wrist_cam` on link6, plus `--out` and `--recompute` options.
- **Collision validation:** `burgers/collision_check.py`, CLI `scripts/validate_collision.py`.
- **`burgers/scene.py`**, an MjSpec builder driven by `SceneConfig`, which Phase 4 will randomise.
  - **Room and decor:** laminate bench with cabinets, back wall with banner, safety signs and pegboard with tools, a reagent shelf, ceiling light panels and 3 lights. Static decor: a metallurgical microscope, grinder/polisher, drawer cabinet, label printer, desiccator, e-stop, and the front-camera tripod.
  - **Texture labels** are generated with PIL into `sim/assets/textures/` (`burgers/textures.py`).
- **Functional objects:**
  - **Tray** (accent blue) centred at (200, 0) mm with 8 pockets:
    - 4 mount pockets at y = +55 and 4 coupon pockets at y = −55, in rows at x 125/175/225/275 mm
    - the column pitch of 110 mm along the grasp axis clears the 100 mm gripper body
  - **Fixture:** universal inspection stage at (0, 190) mm, seat z 58 mm, with an INSPECT label.
  - **Bins:** PASS (green rim and floor label) and FAIL (red), 90 mm inner, 50 mm tall, at (±52, −205) mm. They have 4 quadrant drop spots and a floor collision box extended 20 mm into the bench, which stops coupon tunnelling (both changed in M3).
  - **Specimens:**
    - 4 phenolic mounts (Ø30 × 20 mm, 25 g; black/red/green/blue), each with a polished face and an ID dot
    - 4 steel coupons (20 × 20 × 5 mm, 16 g)
    - ground-truth pass/fail labels
  - **Staging plate:** out of reach, for specimens not used in an episode.
- **Cameras:** `front_cam` on a tripod (0.64, 0, 0.38) m, `top_cam` overhead at 0.9 m, `wrist_cam`. Stills are in `outputs/` and `docs/media/` (`cameras_grid.png`).
- **Scripts:** `scripts/build_scene.py` (writes `sim/lab.xml`), `view_scene.py`, `render_cameras.py`.

**Pocket design** (fingertip 20.9 mm past the TCP, TCP at specimen mid-height):

| | Mount pocket | Coupon pocket | Fixture |
|---|---|---|---|
| fingertip below seat | 10.9 | 18.4 | 10.9 / 18.4 |
| required relief (+3 mm) | 13.9 | 21.4 | 21.4 |
| floor → seat (pedestal) | **16** (clearance 5.1) | **22** (clearance 3.6) | **22** |
| pedestal | Ø16 | Ø10 | Ø14 |
| lead-in rim | r_in 23.5, 3 mm 45° chamfer, top = seat + 8 | r_in 21, seat + 6 | r_in 24, seat + 7 |
| rim arcs (perpendicular to grasp axis) | ±40° | ±12° | ±45° |

- The relief slots run along the grasp axis (world Y) on both sides, down to the floor. They are fan-shaped: the rim exists only in the arcs above.
- The arcs were sized by sampling the open-finger footprint over the specimen jitter (mount ±5 mm; coupon ±2.5 mm and ±30° yaw).

**Gate:**

| Check | Result |
|---|---|
| Self-collision vs the CAD map (1350 poses) | TP 132, FN 0, FP 3, TN 1215: **recall 100 %, FP 0.25 %** (targets ≥ 95 % / ≤ 5 %). The 3 FPs are base_link–finger and base_link–link6 grazes at extreme poses. |
| Baseline before CoACD (single hull per link) | recall 100 %, FP 19.5 % (236 link4–link6) |
| zero, home, rest: robot contacts | 0 / 0 / 0, in both `burgers.xml` and `lab.xml` (home/rest hold, drift 0.000°) |
| arm vs bench/tray at home | no robot–scene contacts over 2 s |
| `make_sim_model.py` idempotent | byte-identical regeneration (test) |
| Servo step test (with the 60 g allowance) | overshoot ≤ 0.05 %; peak speeds J2 3.67 / 3.94, J3 6.25 / 7.87, J5 4.52 / 4.72, J1 4.47 / 4.72 rad/s |
| Top-down reachability | 308 targets: tray pockets × jitter/yaw corners, fixture, bin quadrant drop spots. All solve; radius 130–286 mm; min joint-limit margin 5.1° |
| Scene loads in the viewer; 3 camera stills | `sim/lab.xml` loads standalone. Front/top/wrist stills rendered. |
| tests | 15 passed |

**Decisions:**
- **Wrist camera lens at z = 42 mm instead of 45.** At 45 mm, the fingertips' inner edge projects 12 px outside a 640×480 image with an 80° diagonal FOV (34.8° off-axis vs a 33.9° half horizontal FOV). 42 mm is the −3 mm bound of the yaml's aperture estimate. There, the fingertips enter the image edge as designed (test `test_wrist_cam_sees_fingertips`). Re-measure on hardware.
- **Per-type pockets** (not universal), because a coupon needs a 22 mm pedestal and a narrow Ø10 seat.
- **Coupon position jitter is ±2.5 mm** (mounts ±5 mm); see M3. On a pedestal small enough to clear the fingertips (Ø10), a coupon offset by more than about 3.5 mm would hang off, or the fingers would hit the pedestal. Yaw ±30° is kept.
- **Decor is collision-free.** The wall, bench and decor are visual only, except the bench top, which collides.

**Open issues:** none blocking. The CoACD FPs are acceptable, since they err conservative.

---

## M2: kinematics and motion ✅
**Built:**
- **`burgers/kinematics.py`**
  - closed-form FK
  - `ik_all`: shoulder × elbow × wrist-flip branches, plus ±2π variants of j1/j4/j6, filtered by limits, elbow-up first
  - `ik`: nearest to q_ref (weighted, wrap-aware)
  - wrist singularity: q5 ≈ 0 keeps q4 = q_ref[3]
  - `IKError` for unreachable targets
  - `ik_dls`: damped-least-squares fallback; `solve` = analytic, then DLS
  - `topdown_ik`: tries both gripper symmetries
- **`burgers/trajectory.py`**
  - synchronised trapezoid: one normalised profile; the blend fraction and T are minimised so every joint stays within its vmax/amax
  - chained waypoints
  - Cartesian line: trapezoidal arc length plus orientation slerp, IK at 100 Hz seeded by the previous sample, a continuity check (|Δq| ≤ 1.5·vmax·dt, no branch jump), then a clamped cubic spline at 500 Hz, retimed until within the limits
- **`burgers/robot.py` `BurgersSim`**
  - reset, step, settle, `set_q_target`
  - gripper open/close/width (pad gap = 2·q_finger + 0.4 mm)
  - q, qd, torques (`qfrc_actuator`, which includes the routed gravcomp), TCP pose
  - classified contacts, camera rendering
  - `execute()`: tracking/torque report and unexpected-contact log
  - `check_path()`: kinematic sweep at 50 Hz on a scratch MjData, fingers at the commanded width, optional held specimen attached rigidly to the TCP

**Gate:**

| Check | Result |
|---|---|
| FK vs MuJoCo `tcp` (2000 random in-limit q) | max 2e-13 m / 3e-6° (gate ≤ 0.1 mm / 0.05°) |
| IK(FK(q)) round trip | every branch reproduces the pose; the original q is always among the solutions |
| Singularity / unreachable / DLS | handled (tests) |
| 10-waypoint path at full limits (13.5 s; every joint at 0.84–1.0 × vmax) | RMS tracking **0.013–0.045°**, max 0.14° (gate ≤ 1° RMS) |
| Torque on that path | max \|τ\|/stall J1 0.48, J2 0.57, J3 0.38, J4 0.75, J5 0.64, J6 0.72 (gate ≤ 0.90) |
| Cartesian line | ≤ 0.5 mm deviation from straight; within the vmax/amax limits |
| Path check | rejects robot–robot (CAD-colliding pose) and robot–tray paths |
| tests | 24 passed in total at the end of M2 |

**Decisions:**
- **Velocity/inertia feedforward in `execute()`:** `ctrl = q_ref + ((damping + kv)·qd_ref + (M·qdd_ref)_i + friction)/kp`.
  - The sim servo is a P controller on the back-EMF torque-speed line. Without feedforward, the same path tracks at 1.4–5.6° RMS (9.5° max) and fails the 1° gate.
  - The required torque still goes through the stall-torque clamp, so this is no free lunch.
  - Hardware check: the STS servos have no velocity-feedforward input, so on the real arm the trajectory streamer must send lead-compensated targets the same way, or tolerate the lag.
- **Trapezoid rather than quintic profiles:** time-optimal under the vmax/amax limits. The acceleration steps are absorbed by the servo damping, as tracking ≤ 0.05° shows.


---

## M3: scripted pick-and-place, metrics, recorder ✅
**Built:**
- **`burgers/tasks/sort_specimens.py`**
  - `randomize_episode`, seeded, randomises:
    - which pockets are filled: 3–4 mounts and 3–4 coupons, at least 6 specimens
    - the order and the pass/fail labels
    - mounts ±5 mm, yaw ±30°; coupons ±2.5 mm, yaw ±30° (see M1)
    - unused specimens go to the staging plate
  - **`SortExpert` state machine** (`Stage` enum):
    - pick: PREGRASP 80 mm → DESCEND line → CLOSE (20 N force limit) → VERIFY_GRASP (gap within width −4/+2 mm, both fingers touching) → LIFT → VERIFY_LIFT (object within 5 mm of the TCP)
    - fixture: TO_FIXTURE → PLACE → RELEASE → RETREAT → INSPECT (wrist camera centred over the specimen, PNG in `outputs/inspect/`)
    - sort: REGRASP (same pick sub-machine) → TO_BIN (PASS/FAIL by label, 4 quadrant drop spots) → DROP → NEXT
  - **Recovery:** a failed verification, or a descent rejected by the collision sweep, re-opens, re-observes and retries once; then the specimen is skipped and the stage logged.
  - **Safety:** every segment runs through `check_path` first. During execution, robot contacts outside the allowed finger↔target pairs are logged as unintended collisions.
  - **Grasp yaw:** mounts use the slot axis; coupons use their own yaw + k·90°, nearest the slot axis.
  - **`obs_noise`:** optional perception-noise mode for robustness studies.
- **`burgers/recorder.py` `EpisodeRecorder`**
  - samples at 30 Hz: state (q + width), action (q_cmd + grip_cmd), front/wrist images at 320×240 (configurable), nominal timestamps plus `sim_time`, task, success
  - saved as `outputs/demos/episode_XXXX.npz`; schema in `docs/dataset_schema.md`
- **`scripts/run_sort.py`:**
  - flags: `--episodes --seed --workers --video --video-episodes --record --img --obs-noise-mm`
  - writes `outputs/sort_summary.json`, mp4s (front | wrist) and demos

**Fixes found while building M3** (both in `make_sim_model.py` or the scene, not the export):
- **Finger coupling.** The export's `finger_r = finger_l` equality was soft (solref 0.02), and the fingers had damping 2 with the 20 N actuator on finger_l only.
  - Effect: finger_l slammed shut in about 35 ms while finger_r lagged, shoving the specimen about 9 mm sideways and holding it off-centre.
  - Fix: stiff equality (solref 0.004, solimp 0.99/0.999) plus finger damping 200 N·s/m. The free closing speed is now about 45 mm/s, matching the STS3215's no-load rack speed of about 47 mm/s; the full 20 N acts at stall. The specimen now stays centred to 0.1 mm.
- **Bins.**
  - The 3 mm bin floor let dropped 5 mm coupons tunnel through, so the floor collision box now extends 20 mm into the bench.
  - Repeated drops stacked on one spot, ending above the rim. Bins are now 90 mm inner and 50 mm tall, with four quadrant drop spots.
- **Recorder hook.** `EpisodeRecorder` defines `__len__`, so an empty recorder is falsy. The `if on_step:` checks were changed to `is not None`.

**Gate** (`run_sort.py --episodes 50 --seed 0 --workers 10`, ground-truth poses, 160 s wall):

| Check | Result |
|---|---|
| Specimens sorted correctly | **358 / 358 = 100 %** (gate ≥ 90 %): mounts 181/181, coupons 177/177. All 50 episodes fully successful. |
| Per-stage failure breakdown | none (0 retries) |
| Unintended collisions | **0** |
| Torque saturation | none. Max \|τ\|/stall: J1 0.56, J2 0.67, J3 0.46, J4 0.04, J5 0.74, J6 0.72 (limit 0.90) |
| Mean cycle time per specimen | **13.15 s** (12.2–14.4); an episode with 7–8 specimens takes about 96 s of sim time |
| Mean RMS tracking | 0.005–0.025° per joint |
| Demo video | `docs/media/sort_demo.gif` (3.6 MB, front \| wrist, first specimen at 2.2× speed); full mp4s in `outputs/demo_run/` |
| State-machine tests | fixed seed (3 specimens, both kinds and both bins) sorts all of them, with the full stage sequence checked; injected grasp failure → 1 retry → skip, and the next specimen is unaffected; recorder schema |
| tests | 28 passed |

**Robustness study** (beyond the gate: Gaussian xy error on the observed specimen positions, 20 episodes / 137 specimens each, seed 1000):

| σ | Sorted correctly | Retries | Failures | Unintended contacts |
|---|---|---|---|---|
| 0 (gate) | 100 % | 0 | none | 0 |
| 2 mm | 99.3 % | 5 | 1 tray grasp | 21: brief finger rubs on the pedestal/rim during LIFT |
| 3.5 mm | 46.7 % | 51 | grasp 34, place 26, pregrasp 13 | 88 |

The relief and pedestal clearances (1–3.6 mm) are sized for the pose jitter. Open-loop error of ±2–3 mm on the real arm is therefore marginal, so Phase 4 needs a wrist-camera correction (target ≤ 1 mm) before grasping.

An in-hand offset compensation at PLACE was tried and reverted: it moved the fingers sideways into the fixture relief, and σ = 2 mm results fell to 87.6 %.

---

## Final ✅
- Added `docs/phase3_report.md`: what was built, gate tables M0–M3, decisions, sim-to-real risks and the Phase 4 plan.
- Updated `README.md` (quick start, demo GIF) and `CLAUDE.md` (status, commands, key APIs).
- Regenerated the demo GIF from the final code (`outputs/demo_run/`: 3 episodes, 22/22 sorted, mp4s and npz demos).
- **Open items for Phase 4:**
  - wrist-camera pose correction (needed for real-arm open-loop error)
  - hardware identification of servo kp, armature and friction
  - camera calibration
  - LeRobot conversion

---

## Post-Phase-3: lab world fixes and a runnable README ✅
- **World.**
  - Fixed labels: the banner text was clipped, since 1393 px of text didn't fit a 1024 px texture, and the fonts now auto-fit.
  - The cabinet label box was mis-oriented.
  - Added a ceiling, a second side wall and a top-camera ceiling mount. Bench reflections are off and the polisher cloth is visible.
- **Viewer bug.** `visual.map.znear = 0.005` made the interactive viewer show an empty grey scene for in-memory models (`view_scene.py`, `launch_passive`); the override is removed.
- **New scripts:**
  - `scripts/demo.py`: live sorting in the viewer
  - `scripts/move_to.py`: pose or XYZ, in the viewer or `--headless`
  - `burgers/runtime.py`: rendering backend and ROS warning, plus Ctrl+C handling
  - `burgers/live.py`: real-time viewer pacing
- **README** rewritten around running the robot. The Python snippet is tested (`tests/test_readme_snippet.py`), and `scripts/check_readme.sh` passes from a fresh clone in a clean `env -i` shell and in a ROS-sourced shell.
- **Failure log:** `docs/readme_check.md`.
- **tests:** 30 passed.

---

## v0.4: professional layout, persistent sim session, gentle bin placement ✅
**Structure:**
- The package is now layered: `control/`, `model/`, `world/`, `robot.py`, `tasks/`, `recorder.py`, `ui/`, `cli.py`.
- A single `burgers` command replaces `scripts/*.py`: `sim`, `demo`, `eval`, `record`, `build`, `validate`, `render`.
- `tools/make_sim_model.py` became `burgers.model.build`.
- Docs are reorganised (`design/`, `reports/`, `dev/`), with a new `architecture.md` (Mermaid diagrams), `development.md`, a `docs/README.md` index, and the README rebuilt around the CLI.
- CI: GitHub Actions runs ruff, `burgers build --check` and pytest with OSMesa.
- Ruff config added; lint is clean.

**`burgers sim`: one window, many commands.**
- A physics thread keeps the world running and the arm holding its pose between commands; the terminal prompt runs in the main thread.
- Commands: `home` / `rest` / `zero`, `move`, `line`, `joints`, `jog`, `open` / `close` / `grip`, `sort N`, `shuffle`, `reset`, `view`, `speed`, `status`.
- Ctrl+C cancels the running command; `--headless` runs without a window; `-c` / `--exit` for scripting.
- Viewer panels are hidden (Tab shows them).
- The MuJoCo 3.14 passive viewer segfaults at interpreter shutdown after a programmatic close, so viewer commands end with `runtime.hard_exit()`.

**Gentle placement** (user request: "drop it gently, go a bit lower"):
- The arm lowers into the bin to the lowest collision-free height, ending about 4 mm above the floor or stack (tilt-aware), instead of releasing about 75 mm above the floor.
- The wrist camera faces the bin centre, so its off-axis housing clears the walls.
- The gripper opens only 3 mm per side, then retreats.
- Drop spots moved to ±20 mm, and the emptiest quadrant is chosen first.
- Fixes found in the 100-episode runs:
  - PLACE corrects the in-hand height (a coupon held 2.6 mm low was pushed into the fixture pedestal).
  - The fixture pedestal went from Ø14 to Ø12 mm.

**Recording** stays: it is the Phase 4 data path. It is now `burgers record`, documented in `docs/dataset.md`.

**Gate (re-run):**

| Run | Result |
|---|---|
| 50 episodes (seed 0) | 358/358 (100 %), 0 unintended collisions, 0 retries, max torque 0.75 stall (J5), 14.9 s per specimen |
| 100 episodes (seed 0) | 718/718 (100 %), 0 unintended collisions |
| σ = 2 mm perception noise, 20 episodes | 137/137 (100 %), 6 retries, 16 brief finger rubs |
| tests | 40 passed (about 32 s); ruff clean; `tools/check_readme.sh` passes |
