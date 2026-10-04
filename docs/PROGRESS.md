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
  - **Bins:** PASS (green rim and floor label) and FAIL (red), 76 mm inner, 45 mm tall, at (±45, −205) mm.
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
| Top-down reachability | 296 targets: tray pockets × jitter/yaw corners, fixture, bins. All solve; radius 130–286 mm; min joint-limit margin 5.1° |
| Scene loads in the viewer; 3 camera stills | `sim/lab.xml` loads standalone. Front/top/wrist stills rendered. |
| tests | 15 passed |

**Decisions:**
- **Wrist camera lens at z = 42 mm instead of 45.** At 45 mm, the fingertips' inner edge projects 12 px outside a 640×480 image with an 80° diagonal FOV (34.8° off-axis vs a 33.9° half horizontal FOV). 42 mm is the −3 mm bound of the yaml's aperture estimate. There, the fingertips enter the image edge as designed (test `test_wrist_cam_sees_fingertips`). Re-measure on hardware.
- **Per-type pockets** (not universal), because a coupon needs a 22 mm pedestal and a narrow Ø10 seat.
- **Coupon position jitter is ±2.5 mm** (mounts ±5 mm); see M3. On a pedestal small enough to clear the fingertips (Ø10), a coupon offset by more than about 3.5 mm would hang off, or the fingers would hit the pedestal. Yaw ±30° is kept.
- **Decor is collision-free.** The wall, bench and decor are visual only, except the bench top, which collides.

**Open issues:** none blocking. The CoACD FPs are acceptable, since they err conservative.

---

## M2: kinematics and motion (in progress; session stopped at the usage limit)
**Done:**
- `burgers/kinematics.py`: closed-form FK, `ik_all` (8 branches plus ±2π roll variants, limit-filtered, elbow-up first), `ik` (nearest to q_ref, wrap-aware), wrist-singularity handling, `IKError`, `ik_dls` (DLS fallback), `topdown_ik`.
- `tests/test_kinematics.py` passes: 2000 random poses against MuJoCo `tcp`, error 2e-13 m / 3e-6° (gate ≤ 0.1 mm / 0.05°). The round trip recovers the original q on every branch.

**Resume here (plan in `~/.claude/plans/read-docs-prompt-phase3-md-and-execute-golden-muffin.md`):**
1. `burgers/trajectory.py`:
   - synchronised trapezoid within vmax/amax
   - Cartesian line via IK at 100 Hz with continuity checks
2. `burgers/robot.py` `BurgersSim`:
   - `execute()` with feedforward `ctrl = q_ref + ((damping + kv)·qd_ref + M_ii·qdd_ref)/kp`. Without it, the pure P servo lags about 9° at 2 rad/s.
   - tracking/torque report, `check_path()`
3. M2 gate tests: 10-waypoint path at full limits, ≤ 1° RMS, ≤ 90 % stall.
4. M3: the sort expert, `run_sort.py`, the recorder, 50-episode gate.
5. Final report.
