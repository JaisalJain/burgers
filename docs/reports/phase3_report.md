# Burgers: Phase 3 report (MuJoCo sim, motion stack, scripted sorting)

_2026-10-04. Repository: `JaisalJain/burgers`. Detailed log: [`dev/progress.md`](../dev/progress.md). Architecture: [`architecture.md`](../architecture.md)._

![sorting demo: front camera | wrist camera](../media/sort_demo.gif)

## What was built
- **Lab-bench scene.** It is built programmatically with MjSpec in `burgers/scene.py`, driven by `SceneConfig` so Phase 4 can randomise it. The static export is `sim/lab.xml`.
  - **Room:** laminate bench, wall with a banner, safety signs and a pegboard, ceiling light panels.
  - **Decor** (collision-free and out of reach): metallurgical microscope, grinder/polisher, specimen cabinet, label printer, desiccator, e-stop.
  - **Functional, colliding objects:**
    - a 3D-printable specimen tray with 8 per-type pockets: pedestal, 3 mm lead-in rim, finger-relief slots
    - an inspection fixture at (0, 190) mm
    - PASS/FAIL bins at (±52, −205) mm
    - 4 phenolic metallographic mounts and 4 steel coupons with ID dots and pass/fail labels
- **Cameras:** `wrist_cam` on link6, `front_cam` on a tripod, `top_cam` overhead, all 640×480.
- **Collision model** (`burgers/model/build.py`, run by `burgers build`; the CAD export is never edited):
  - CoACD hulls, at most 16 per link, cached with a manifest
  - finger plate and TPU pad boxes (μ 1.0, condim 4)
  - stiff finger coupling and realistic closing speed
  - a 60 g mass allowance, with kv recomputed afterwards
- **Kinematics and motion:** closed-form IK with every branch, limit filtering, the singularity case and a DLS fallback. Synchronised trapezoid profiles at vmax/amax, Cartesian straight lines, `BurgersSim` with servo feedforward, and a collision-aware path check.
- **Task:** the `SortExpert` state machine (tray → fixture → wrist-camera inspection → regrasp → bin), with verification, one retry then skip, per-episode randomisation and metrics.
- **Data:** a 30 Hz recorder with a LeRobot-style schema ([`dataset.md`](../dataset.md)), plus `burgers eval` / `burgers record` for episodes, videos, demos and the metrics JSON.

![lab bench: front, top, wrist and overview](../media/cameras_grid.png)

## Sim model highlights
- **Servo model.** kp reaches stall torque at 5° of error. Joint damping is the motor's back-EMF torque-speed line (stall / no-load speed), kv is set for ζ 0.9 at worst-case inertia, and gravity compensation is routed through the actuators so it counts against the torque limit. Step response: no overshoot, and peak speeds stay under the no-load speed.
- **Collision model.** Up to 16 CoACD hulls per link, validated against the Fusion B-rep self-collision map: recall 100 %, false positives 0.25 %. The fingers use plate and TPU-pad boxes (μ 1.0, condim 4).
- **Gripper.** Force-limited to 20 N. The fingers are rigidly coupled like the real rack and close at about 45 mm/s, matching the STS3215's no-load speed.
- **Mass allowance.** 60 g for screws, inserts and cables, spread over the moving links.
- **Motion.** Closed-form IK (all branches) with a DLS fallback, synchronised trapezoid profiles at vmax/amax, and Cartesian straight lines. Servo feedforward gives ≤ 0.05° RMS tracking at the full trajectory limits.

## Gate results
### M0: repo and tooling
| Check | Result |
|---|---|
| `.gitignore`, `.venv` and `MUJOCO_LOG.TXT` purged from history (pack 64.5 → 8.3 MB) | ✅ |
| GitHub repo, conventional commits, no Claude co-author lines | ✅ |
| Smoke test: scene loads; home and rest hold (< 0.01°) with 0 contacts | ✅ |

### M1: scene, cameras, collision model
| Check | Result |
|---|---|
| Self-collision vs the Fusion map (1350 poses, 132 colliding) | **recall 100 %** (132/132), **false positives 0.25 %** (3/1218). Before CoACD: FP 19.5 %. |
| zero, home and rest robot contacts (robot model and lab scene) | 0 / 0 / 0; no arm–bench or arm–tray contact at home |
| Sim-model build idempotent (`burgers build --check`) | byte-identical regeneration (a cached run takes 0.25 s; CoACD takes about 3.5 min on change) |
| Servo step test with the mass allowance | overshoot ≤ 0.05 % (≤ 2 % allowed); peak speeds J2 3.67 / 3.94, J3 6.25 / 7.87, J5 4.52 / 4.72, J1 4.47 / 4.72 rad/s |
| Top-down reachability of every task target | 308 targets: pockets × jitter/yaw corners, fixture, bin drop spots. All solve; radius 130–286 mm; joint-limit margin ≥ 5.1° |
| Camera stills | front, top, wrist and overview in `docs/media/`. The fingertips enter the wrist-image edge. |

### M2: kinematics and motion
| Check | Result |
|---|---|
| FK vs MuJoCo `tcp`, 2000 random in-limit poses | 2e-13 m / 3e-6° (gate ≤ 0.1 mm / 0.05°) |
| IK(FK(q)) round trip, all branches | exact; the original q is always among the solutions |
| 10-waypoint path at full limits (every joint at 0.84–1.0 × vmax) | RMS tracking **0.013–0.045°**, max 0.14° (gate ≤ 1°) |
| Torque on that path | ≤ **0.75 × stall** (gate ≤ 0.90) |
| Path check | rejects self-collision and robot–tray paths |

### M3: scripted sorting (randomised episodes, seed 0)
Results are with the final v0.4 expert, including gentle bin placement.
- **Gate:** episodes 0–49.
- **Confirmation run:** 100 episodes (718 specimens).

| Check | Gate (50 episodes) | 100 episodes |
|---|---|---|
| Specimens sorted correctly (gate ≥ 90 %) | **358 / 358 (100 %)**; all episodes fully successful | **718 / 718 (100 %)** |
| Failure breakdown by stage | none; 0 retries (recovery covered by an injected-failure test) | none; 0 retries |
| Unintended collisions | **0** | **0** |
| Torque saturation (limit 0.90) | none. Max \|τ\|/stall: 0.56 / 0.63 / 0.47 / 0.04 / 0.75 / 0.72 | none (max 0.75, J5) |
| Mean cycle time per specimen | **14.9 s** (14.0–16.1 s; tray → fixture → inspect → bin) | 14.9 s |
| Mean RMS tracking | 0.005–0.026° per joint | — |
| Demo | `docs/media/sort_demo.gif`; mp4s and npz demos from `burgers eval --video` / `burgers record` | |

The first Phase 3 run, before gentle placement, sorted 358/358 at 13.15 s per specimen. Each specimen now takes about 1.7 s longer, because it is lowered into the bin instead of dropped from about 75 mm.

**Robustness beyond the gate:** Gaussian xy error on the perceived specimen poses, 20 episodes (137 specimens) per level, seed 1000.

| σ | Sorted correctly | Retries | Unintended contacts |
|---|---|---|---|
| 0 | 100 % | 0 | 0 |
| 2 mm | 100 % | 6 | 16 (brief finger–pedestal/rim rubs on lift) |
| 3.5 mm (Phase 3 expert) | 46.7 % | 51 | 88 |

## Design decisions
- **History rewrite (approved):** the local initial commit was amended before the first push to drop `.venv` (64 MB).
- **Collision model:** CoACD hulls cached with a SHA-256 manifest. This makes regeneration deterministic and fast, and decomposition reruns only on a CAD change.
- **Fingers:** primitive plate and pad boxes. Pads use μ 1.0, condim 4, an elliptic cone and impratio 10 for stable force-limited grasps.
- **Finger coupling:** a stiff `finger_r = finger_l` equality with 200 N·s/m damping per finger. This fixed asymmetric closing that shoved parts 9 mm off-centre, and gives the real servo's ~45 mm/s rack speed.
- **Mass allowance:** 60 g spread in proportion to link mass; kv is recomputed afterwards.
- **Wrist-camera aperture at 42 mm, not 45:** this is the −3 mm bound of the estimate. At 45 mm the fingertips project 12 px outside the image.
- **Per-type pockets:**
  - seat 16 mm above the relief floor for mounts and 22 mm for coupons (fingertip 20.9 mm − h/2 + 3 mm)
  - rim arcs only perpendicular to the grasp axis (mounts ±40°, coupons ±12°), sized by sampling the finger footprint
- **Coupon jitter ±2.5 mm (not ±5):** a pedestal narrow enough to clear the fingertips cannot support a coupon offset further. Mounts keep ±5 mm, and both keep ±30° yaw.
- **Synchronised trapezoid profiles:** time-optimal under vmax/amax; tracking stays ≤ 0.05°.
- **Servo feedforward:** `ctrl = q_ref + ((damping + kv)·qd + M·qdd + friction)/kp`. Without it, tracking is 1.4–5.6° RMS. The torque still passes the stall clamp.
- **Collision sweep before every segment:** contacts present at a segment's start are tolerated until they first separate (e.g. the specimen leaving its seat). A held specimen is swept rigidly with the TCP.
- **Bins:** 90 mm with quadrant drop spots (±20 mm), and floor collision boxes extended into the bench so thin coupons can't tunnel through.
- **Gentle drop (v0.4):** the arm lowers each specimen into its bin to the lowest collision-free height, ending about 4 mm above the floor or stack, with the wrist camera facing the bin centre so its off-axis housing clears the walls. It then opens only 3 mm per side. Before this, specimens fell from about 75 mm above the floor.
- **Recording is opt-in:** about 220 MB per full episode at 320×240. The 50-episode gate records metrics only.
- **Nominal timestamps** (`frame_index/fps`) plus `sim_time`. Physics steps are 2 ms, so samples land within 2 ms of each 30 Hz tick.

## Known limitations and sim-to-real risks
- **Backlash and open-loop accuracy:** STS gears have about 0.5° backlash, and the expected TCP error is ±2–3 mm. The robustness study shows σ ≥ 3 mm breaks the scripted expert, and even 2 mm causes light rubs on the relief. A wrist-camera pose correction (≤ 1 mm) before each grasp is needed.
- **Servo parameters to identify on hardware:**
  - the real P gain (kp is modelled as stall torque at 5° of error)
  - armature (0.02 / 0.08 estimates) and frictionloss (0.02–0.10)
  - the back-EMF damping line, and the gripper's closing speed and force-limit behaviour (20 N register)
- **Feedforward:** STS servos take only position targets, so the streamer must send the same lead-compensated targets. At 2 rad/s the uncompensated lag is about 9°.
- **Camera calibration:** the wrist lens position (±3 mm), its FOV (80° diagonal assumed) and the front/top camera extrinsics are nominal. Calibrate intrinsics, and hand-eye calibrate the wrist camera.
- **Friction and contact:** pad μ 1.0, specimen μ 0.6 and the solref/solimp values are guesses. Phenolic vs TPU vs steel friction should be measured. Drop dynamics into the bins are only roughly modelled.
- **Ground truth:** specimen poses and labels are perfect in sim; the labels stand in for an inspection result.
- **Collision false positives:** the 3 known false-positive poses (base_link–finger and base_link–link6 at extreme poses) are conservative.

## Proposed Phase 4 plan
1. **Domain randomisation through `SceneConfig`:**
   - lighting intensity and colour, bench, tray and specimen colours, textures and decor presence
   - camera extrinsics (±1 cm / ±2°) and FOV
   - tray and fixture pose, specimen pose noise, friction (μ 0.4–1.2), masses (±20 %)
   - servo kp, damping and backlash (deadband), plus action latency (0–40 ms)
2. **Perception:** a wrist-camera specimen detector and pose estimator. Training data comes free from sim ground truth; the target is ≤ 1 mm xy and ≤ 3° yaw. Pass/fail classification comes from the inspection snapshot.
3. **Demonstrations:**
   - scripted-expert demos at scale (`burgers record`, about 500 episodes at 160×120 or 224×224), including noisy-perception episodes with recoveries
   - a small set of teleop demos on the real arm (leader arm or SpaceMouse) for real-world fine-tuning
4. **Dataset:** convert the npz files to a LeRobot dataset (mapping in [`dataset.md`](../dataset.md)) and push it to the hub as a private dataset.
5. **Policies:** train ACT (chunk 50, ResNet18 backbones for front and wrist) and diffusion policy on the RTX 5060 (8 GB, mixed precision, batch 8–16). Start with single sub-skills (pick from tray, place on fixture) before the full task.
6. **Evaluation protocol:**
   - 100 held-out randomised sim episodes per policy, with fixed seeds, reporting success per stage, sorted correctly %, unintended contacts, cycle time and max torque/stall
   - then a sim-to-real check on hardware: 20 trials per stage with the same metrics, plus TCP accuracy measured against a dial gauge or fiducials

## How to reproduce
```bash
source .venv/bin/activate
python -m pytest -q                                      # all gates (40 tests)
burgers validate                                         # collision confusion matrix, servo, reachability
burgers eval --episodes 50 --seed 0 --workers 10         # M3 gate -> outputs/sort_summary.json
burgers eval --episodes 20 --seed 1000 --workers 10 --obs-noise-mm 2   # robustness
burgers record --episodes 3 --video                      # demonstrations + videos
```
