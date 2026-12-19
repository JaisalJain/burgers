# arm6 — Phase 1: Physics Study & Design Basis

_6-DOF 3D-printed AI-assisted arm. Written 2026-10-03; rev 2026-10-04: l_34 45 → 75, J3 limits −110/+135, gripper torque fixed._
_Companion files: `design_params.yaml` (parameters for CAD) and `arm_model.py` (reference FK/IK model)._

---

## 0. Summary

| Item | Result |
|---|---|
| Architecture | 6R anthropomorphic arm with a **spherical wrist** + parallel 2-finger gripper (7 actuators) |
| Link lengths | shoulder height **d1 = 110**, upper arm **a2 = 160**, forearm **a3 = 150**, wrist centre→TCP **d6 = 100** mm |
| Top-down pick band on the table | **120–308 mm** radius from base axis (gripper vertical). It was 95–308 in Phase 1; Phase 2 elbow clearance limits J3 to +135°. |
| Max horizontal reach | 410 mm at shoulder height (beyond the rated zone) |
| Rated zone | 200 g anywhere with TCP radius ≤ 300 mm |
| Moving mass (est.) | ~850 g (similar to myCobot 280) |
| Actuators | J1 STS3215 · **J2 STS3250 + 2:1 belt** · J3 STS3250 · J4–J6 + gripper STS3215 (all 12 V Feetech bus servos) |
| Worst static torque, rated zone | J2 1.99 N·m (70% of continuous rating) · J3 1.15 N·m (73%) · J5 0.32 N·m (32%) |
| Payload headroom | ~300 g before J3 reaches 88% of continuous rating |
| Expected positioning error (estimate) | ±2–3 mm open-loop, mostly servo backlash. Fine for vision-guided pick-and-place, not for tight insertion. |
| Structure | PETG. Tube bending stress < 1 MPa, so joints, bosses and bearing seats govern the design, not the links. |
| Base | ~2.6 N·m net tipping moment, so it must be bolted to a baseplate |

---

## 1. Requirements (interpreted)

| ID | Requirement | Source / note |
|---|---|---|
| R1 | 6 arm DOF + gripper | Project goal. 6 arm joints, gripper extra (myCobot convention). |
| R2 | Payload 200 g within 30 cm | Project goal, taken strictly: 200 g with TCP anywhere ≤ 300 mm horizontally from the base axis, **including top-down table picks out to 300 mm**. |
| R3 | 3D-printable structure, Fusion 360 CAD | Project goal |
| R4 | Vision: wrist camera (+ scene camera later) | Project goal; standard for imitation learning |
| R5 | Off-the-shelf actuators with position feedback, Python-drivable, LeRobot-compatible | Phase 0 decision (Python-first) |
| R6 | Simulation-ready: URDF with correct axes, masses, inertias | Phase 0 decision (no printing yet) |
| R7 | Anchor task: materials-lab sample handling (pick specimen from tray → fixture/station → sort) | Phase 0 |
| R8 | Joint motion: ≤ 2 rad/s and 5 rad/s² (J1–J3); ≤ 3 rad/s and 10 rad/s² (J4–J6) | Design choice: TCP speeds up to ~0.5–0.8 m/s, adequate for lab handling |

---

## 2. Kinematic architecture

**Chosen: anthropomorphic 6R with spherical wrist** (J1 yaw, J2 shoulder pitch, J3 elbow pitch, J4 forearm roll, J5 wrist pitch, J6 tool roll; J4/J5/J6 axes intersect).

Why:
- **Closed-form IK** (position and orientation separate cleanly). It is fast, exact and easy to debug, which matters for generating scripted demonstrations for imitation learning in Phase 5.
- It is the textbook and industrial convention (PUMA-type), so it maps directly onto robotics coursework.
- Every pose in the rated zone can be reached in several tool orientations.

Alternatives rejected:
- **5-DOF + gripper (SO-101 style)**: cheaper, but not 6-DOF and can't set arbitrary tool orientation.
- **UR / myCobot-style offset wrist**: compact, but the IK is more involved (8 branches, usually numerical) and it is harder to reason about.
- **SCARA / delta**: no tool tilt, so it doesn't fit general manipulation.

The cost of the choice: the wrist brackets must make three servo axes intersect within ±0.5 mm, which is the hardest CAD detail.

### 2.1 Frames (URDF convention, zero pose = "candle", arm straight up)

World: Z up, table at z = 0, base axis at x = y = 0. Positive J2/J3/J5 tilt the arm toward **+X**.

| Joint | Parent → child | Origin (in parent frame, mm) | Axis | Limits (deg) |
|---|---|---|---|---|
| j1 | base_link → link1 | (0, 0, 60) | Z | ±170 |
| j2 | link1 → link2 | (0, 0, 50)  → J2 axis at z = 110 | Y | ±100 |
| j3 | link2 → link3 | (0, 0, 160) | Y | −110 / +135 (Phase 2 elbow clearance) |
| j4 | link3 → link4 | (0, 0, 75) (l_34 = 75, was 45; servo overlap) | Z | ±170 |
| j5 | link4 → link5 | (0, 0, 75) → wrist centre 150 above J3 | Y | ±115 |
| j6 | link5 → link6 | (0, 0, 40) | Z | ±170 |
| tcp | link6 → tcp (fixed) | (0, 0, 60) → TCP 100 above wrist centre | – | – |

Servos have 360° magnetic encoders, so these limits are set by cables and self-collision.

### 2.2 Closed-form IK (implemented in `arm_model.ik`, verified against Pinocchio FK: round-trip error < 1e-12 over 4000 random poses)

1. Wrist centre: **p_w = p − d6 · ẑ_tool**
2. q1 = atan2(p_w,y, p_w,x); r = √(p_w,x² + p_w,y²); s = p_w,z − d1
3. D = (r² + s² − a2² − a3²) / (2·a2·a3); **q3 = ±acos(D)** (+ = elbow-up)
4. q2 = atan2(r, s) − atan2(a3·sin q3, a2 + a3·cos q3)  (angles measured from vertical)
5. R36 = (Rz(q1)·Ry(q2+q3))ᵀ · R_target = Rz(q4)·Ry(q5)·Rz(q6) → ZYZ Euler: q5 = atan2(√(r13²+r23²), r33), q4 = atan2(r23, r13), q6 = atan2(r32, −r31)
6. Singularities: q3 → 0 (arm stretched; the study keeps |q3| ≥ 10°), q5 → 0 (wrist; q4 and q6 merge), and the wrist centre on the J1 axis.

---

## 3. Link-length trade study

Sweep: a2 = 120–180 mm, a3 = 110–170 mm (d1 = 110, d6 = 100). For each pair: the top-down pick band on the table, and the worst gravity torque at J2/J3 over the rated zone (TCP r ≤ 300 mm, z 0–300 mm, 6 in-plane pitches + 10 random orientations, 200 g payload).

| a2 | a3 | top-down band (mm) | J2 worst (N·m) | J3 worst (N·m) |
|---|---|---|---|---|
| 140 | 140 | 85–278 | 1.82 | 1.08 |
| 150 | 140 | 90–288 | 1.84 | 1.08 |
| **160** | **150** | **95–308** | **1.99** | **1.13** |
| 150 | 160 | 95–308 | 1.97 | 1.19 |
| 180 | 140 | 108–318 | 2.02 | 1.08 |

Findings:
- **J2 torque in the rated zone barely depends on link length** (1.7–2.0 N·m across the whole sweep), because the payload moment is capped by the 300 mm rated radius. Self-weight drives the differences.
- The smallest arms that reach **300 mm top-down** need a2 + a3 ≈ 310 mm. **160/150** is preferred over 150/160 because a longer forearm loads J3, the smaller motor.
- Going from 150/140 to 160/150 costs only +0.15 N·m at J2 and buys strict compliance with "30 cm". Chosen.

Sensitivity (baseline 160/150):
- d6 100→130 mm: J3 +0.08, J5 +0.07 N·m. A longer gripper is acceptable up to 130 mm.
- d1 90–130 mm: negligible effect.
- Payload 250 g / 300 g: J2 2.13 / 2.28 N·m, J3 1.26 / 1.38 N·m. So **~300 g is the practical ceiling**.

---

## 4. Workspace

- **Top-down table picks:** 120 mm ≤ r ≤ 308 mm over J1 ±170° (rev 2026-10-04; it was 95 mm before the elbow limit). That is about 0.24 m² of usable table.
- Dexterity (number of tool pitches reachable) peaks at r ≈ 100–250 mm, z ≈ 100–350 mm. Put fixtures that need angled approaches there.
- **Suggested bench layout** for the anchor task (top view, base at origin): specimen tray at x 140–240, y ±60; fixture/station at (0, 190); sort bins at (0, −200). All inside the top-down band.
- Dead zone: r < 120 mm near the base (keep it clear and use it for cable exit).

---

## 5. Mass model

Servos use catalogue mass + 8 g for horn and screws. Printed structure is PETG thin-wall tubes; +15% for fasteners, bearings and cables.

| Link | Contents | Mass (g) |
|---|---|---|
| link1 turret | J2 motor (STS3250), belt pulleys, turret bracket | 216 |
| link2 upper arm | 40×30×2.4 tube, J3 motor at elbow | 179 |
| link3 elbow | elbow bracket, J4 motor | 98 |
| link4 forearm | 32×26×2.0 tube, J5 motor at wrist | 110 |
| link5 wrist | wrist bracket, J6 motor | 86 |
| link6 gripper | gripper body + fingers, gripper servo, wrist camera | 164 |
| **Total moving** | | **852** (843 after l_34 = 75; link4 budget 100 g) |

Design rule: **mount each motor on the link nearest the base** (J2's motor sits on the turret, not on the upper arm).

---

## 6. Torque budget & actuator selection

### 6.1 Method
- **Gravity torque**: Pinocchio `computeGeneralizedGravity` on the reference URDF (with a 200 g payload at the TCP), maximised over every feasible IK solution in the rated zone.
- **Dynamic bound** (conservative): |g(q)| + |M(q)|·a_max + max|C(q,v)v| over velocity sign combinations at v_max.
- **Sizing rule**: worst *static* torque ≤ the servo's **rated (continuous)** torque; worst *dynamic* torque ≤ 60% of **stall**.

### 6.2 Results (N·m, at the joint)

| Joint | Actuator | Rated / stall at joint | Static worst | Dynamic bound | Static / rated | Dynamic / stall |
|---|---|---|---|---|---|---|
| J1 | STS3215-C018 | 0.98 / 2.94 | 0 (gravity-free) | 1.01 | – | 34% |
| J2 | STS3250 + 2:1 belt (η 0.9) | 2.83 / 8.82 | **1.99** | 2.99 | **70%** | 34% |
| J3 | STS3250 | 1.57 / 4.90 | **1.15** | 1.57 | **73%** | 32% |
| J4 | STS3215-C018 | 0.98 / 2.94 | 0.31 | 0.49 | 32% | 17% |
| J5 | STS3215-C018 | 0.98 / 2.94 | 0.32 | 0.54 | 32% | 18% |
| J6 | STS3215-C018 | 0.98 / 2.94 | 0.005 | 0.01 | ~0% | ~0% |

Beyond the rated zone, at full horizontal stretch (TCP at 410 mm) with 200 g: J2 2.37 N·m (84% of rated, 27% of stall). It can hold that briefly but should not dwell there.

No-load joint speeds: J2 3.9 rad/s, J3 7.9 rad/s, others 4.7 rad/s, all above the 2–3 rad/s design limits.

### 6.3 Shoulder options considered

| Option | Rated at joint (N·m) | Meets static? | Notes |
|---|---|---|---|
| STS3215 direct | 0.98 | ✗ | – |
| STS3250 direct | 1.57 | ✗ | 1.99 needed |
| **STS3250 + 2:1 timing belt** | **2.83** | ✓ | **Chosen.** Motor sits on the turret (lighter arm). Belts add compliance but no gear backlash. |
| 2× STS3250 direct (dual) | 3.14 | ✓ | Fallback. Compact, but the two servos fight each other unless carefully calibrated, and it uses more current. |
| STS3215 + 3:1 belt | 2.65 | ✓ | Cheaper, slower (1.6 rad/s), larger joint pulley |
| Counterbalance spring + STS3250 | – | ✓ (likely) | Possible v2; nonlinear, more parts |

**J2 belt sizing:** 36T motor : 72T joint pulley (GT2, joint pitch radius 22.9 mm). Belt tension is about 87 N in the static worst case and 131 N at peak, which calls for **10 mm GT2 or HTD-3M 9 mm**; 6 mm GT2 is not enough. Check this against the belt supplier's rated working tension before buying. The motor pulley needs an **outboard bearing**, so belt tension doesn't side-load the servo's output bearing. The belt also needs a tensioner (slotted motor mount or idler).

### 6.4 Why Feetech STS (vs Dynamixel or steppers)
- 12-bit absolute magnetic encoder, daisy-chained TTL bus, one 12 V supply, and Python drivers (LeRobot supports the STS series). SO-100/101 arms prove the ecosystem.
- Cost is far below Dynamixel XM-class servos with similar torque. The Dynamixel XL430 (1.5 N·m stall) is too weak for J2/J3.
- Steppers + reducers (PAROL6/AR4 style) give more torque and precision but need drivers, homing, and much more mass and complexity. That's overkill for 200 g.

---

## 7. Transmission, bearings & structure

### 7.1 Joint design rules
- **J1**: the servo carries *torque only*. A large-diameter bearing (6810 class, a turntable bearing, or a printed ball race with 6 mm balls) takes the arm's overturning moment of about 3.7 N·m about the base axis.
- **J2**: the shoulder shaft is supported by two bearings, one in each turret cheek. The joint pulley is fixed to link2. The motor sits on the turret.
- **J3**: STS3250 direct. Use the **double-shaft** feature: a U-bracket supports the idle side so the link isn't cantilevered off the servo spline.
- **J4–J6**: compact servo brackets. The wrist brackets must make the J4/J5/J6 axes intersect (±0.5 mm).
- Servo horn joints: use M3 screws into the metal horn plus a printed boss. **Never drive load through printed splines.**

### 7.2 Material: PETG (PLA acceptable for prototypes)
- PETG (printed, from the Ultimaker TDS): E ≈ 1.9 GPa (XY) / 1.7 GPa (Z); flexural strength 79 MPa (XY) / 50 MPa (Z).
- PETG is preferred over PLA because it is tougher, creeps less under sustained load, and tolerates servo heat (servos run warm; PLA softens around 55–60 °C).
- **Link bending check** (rated-zone dynamic moment, worst case):
  - upper arm 40×30×2.4 tube, M = 3.0 N·m: σ = 0.9 MPa
  - forearm 32×26×2.0 tube, M = 1.55 N·m: σ = 0.8 MPa
  - Allowable stress, conservatively, is 50 MPa (Z) / 4 = 12.5 MPa. **More than 10× margin, so link tubes are not critical.**
- What actually governs: screw bosses, servo-horn interfaces, bearing seats, thin cheeks, and **layer orientation**. Print links so the bending loads act along the layers (in XY), not across them.
- Link bending deflection at the TCP, full stretch with payload: ~0.35 mm. Negligible next to servo backlash.
- Fusion FEA (Phase 2): check horn interfaces, the J2 turret cheeks and the gripper fingers, not the tubes.

---

## 8. Accuracy budget (estimate)

| Source | Contribution at TCP (worst pose in rated zone) |
|---|---|
| Encoder resolution 0.088°/step (J2 0.044° with 2:1) | ≤ 1.4 mm worst-case sum (sub-mm typical) |
| Gear backlash ±0.5°/servo, all joints worst-aligned | 9.8 mm (unrealistic upper bound) |
| Backlash, RSS | 5.0 mm |
| Backlash, RSS with gravity preloading J2, J3, J5 (realistic) | **~2.9 mm** |
| Link bending | ~0.35 mm |

**Implications for the design and the anchor task:**
- Expect roughly ±2–3 mm open-loop (myCobot 280 claims ±0.5 mm repeatability).
- **Vision closed-loop** (wrist camera correcting the final approach) is part of the design, not optional.
- Fixtures and trays need **≥3 mm lead-in chamfers**. Fingers get **V-grooves** so they self-centre on the part.
- Keep wrist joints gravity-loaded where possible during precise moves.

---

## 9. Gripper

- Parallel 2-finger, rack-and-pinion, one STS3215 (same bus). Opening 0–60 mm, fingers 45 mm long, TPU or silicone pads.
- Required grip force: 200 g payload, μ = 0.5, 5 m/s² lift acceleration, safety factor 2 → **5.9 N normal force per finger**. One pinion (10 mm pitch radius, 20 mm pitch diameter, e.g. module 1 × 20T) drives **both** racks, so it needs 2 × 5.9 N × 10 mm / 0.8 efficiency = **0.148 N·m**, 15% of the servo's rated torque. (Corrected 2026-10-04; it was 0.074, which counted only one finger.) **Use the servo's torque-limit register** so it doesn't crush samples.
- TCP = mid-pad. Fingers slide along ±Y of link6; the wrist camera sits on the +X side looking along the tool axis (32×32 mm USB board, ~35 mm off-axis).
- URDF: two prismatic finger joints, the second as a `mimic` of the first.

---

## 10. Base & stability
- Static tipping moment at full stretch with payload: ~3.7 N·m about the base axis. Net of a 0.6 kg printed base over a 70 mm radius, ~2.6 N·m still tips it.
- Free-standing would need about 7 kg of ballast. Instead, **bolt the base to a ≥300×300 mm baseplate** (plywood or aluminium) with ≥4× M5, or clamp it.
- Base footprint ≈ 140 mm diameter. It houses the bus-servo adapter, the 12 V inlet and cable strain relief.

---

## 11. Electronics & power (design envelope only)
- 7 servos on one 12 V TTL bus with daisy-chained 3-pin cables routed inside hollow links. Leave ≥8 mm cable passages at every joint and a service loop for ±170° rotation.
- PC ↔ USB bus-servo adapter (FE-URT-1 or Waveshare type), so Python runs on the laptop. A Raspberry Pi or ESP32 can be added later for standalone use.
- Power: the sum of the theoretical stall currents is 21.9 A, never all at once. Use a **12 V 10 A supply** with a bulk capacitor; typical draw is 1.5–4 A.
- Cameras: wrist (eye-in-hand) + fixed scene camera, both USB UVC.

---

## 12. Implications for simulation (Phases 3–5)
- The URDF generated by `make_urdf` in `arm_model.py` is the reference: boxes for geometry, correct joint frames, Phase 1 masses and inertias. Use it to test the MuJoCo pipeline before the CAD is done, and compare the Fusion export against it.
- MuJoCo actuators: position servos with force limits equal to each joint's stall torque (J2 8.8 N·m, J3 4.9 N·m, others 2.9 N·m). Add `armature` (reflected rotor inertia, unknown; start around 0.005–0.02 kg·m² at the 1:345 joints, more on J2) and joint damping, then tune.
- Model backlash and encoder quantisation as noise or domain randomisation in Phase 5, so learned policies survive the ±2–3 mm reality.

---

## 13. Key component list (approximate)
| Item | Qty | Note |
|---|---|---|
| Feetech STS3250 (12 V, 50 kg·cm) | 2 | J2, J3. ₹5,685 ex-GST at Evelta (Oct 2026) |
| Feetech STS3215-C018 (12 V, 30 kg·cm) | 5 | J1, J4, J5, J6, gripper. ~US$26 each |
| GT2 10 mm belt + 36T/72T pulleys + idler | 1 set | J2 |
| Bearings: 1 large (J1), 2–4 small (J2, J3, motor pulley) | – | sizes set in CAD |
| Bus-servo USB adapter, 12 V 10 A PSU | 1 each | |
| USB cameras (wrist 32×32 mm board + scene) | 2 | |
| PETG filament | ~0.6 kg | |

---

## 14. Risks & open items
1. **"30 cm"** is interpreted in the strictest reading. For a smaller work area, the links can shrink (see §3).
3. **Servo STEP models**: get them from Feetech or GrabCAD and verify dimensions against the datasheet (45.2 × 24.7 × 35 mm).
4. **Spherical-wrist packaging** is the hardest CAD detail. If the axes can't be made to intersect, keep the offset small (≤10 mm) and record it; IK then becomes numerical.
5. **Mass growth in CAD**: if any link exceeds its budget by >20%, recheck the torque budget (§6) with the as-built masses.
6. **J3 at 73%** of its continuous rating in the worst pose. If CAD mass grows, consider a 1.5:1 belt at J3 or lighter wrist servos.

---

## 15. Sources
- Feetech STS3215 datasheet (19.5 kg·cm @7.4 V, 1:345, ±0.5° backlash, 0.088° resolution): https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf
- STS3215-C018 12 V variant (30 kg·cm stall, 10 kg·cm rated, 0.222 s/60°): https://aifitlab.com/products/feetech-sts3215-servo-motor
- STS3250 (50 kg·cm stall, 16 kg·cm rated, 74.5 g, 0.133 s/60°, double shaft): https://evelta.com/sts3250-12v-50kg-360deg-magnetic-encoder-double-shaft-ttl-servo/
- Dynamixel XL430-W250 (1.5 N·m stall @12 V): https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/
- Ultimaker PETG TDS (printed tensile and flexural properties, XY vs Z): https://um-support-files.ultimaker.com/materials/2.85mm/tds/PETG/Ultimaker-PETG-TDS-v1.00.pdf
- myCobot 280 (250 g, 280 mm, ±0.5 mm, 850 g): https://www.tindie.com/products/24127
- fusion360-urdf-ros2 exporter rules: https://github.com/runtimerobotics/fusion360-urdf-ros2
