# arm6 Fusion scripts (Phase 2 + v2)

Fusion file: project **robo-arm** → **arm6** (Z-up, mm, parametric). The old Y-up `robo-arm` file was deleted on 2026-10-04.

Run these in order on the open `arm6` design, either via the Fusion MCP (`featureType: script`) or from Scripts and Add-Ins. Each script has a `run(context)` entry point.

| Script | Milestone | What it does |
|---|---|---|
| `gen_params.py` | – | Runs outside Fusion (needs PyYAML): `python gen_params.py design_params.yaml > 00_params.py` |
| `00_params.py` | 1 | Creates or updates every User Parameter. Rerun it after editing the yaml. |
| `01_skeleton.py` | 1 | Root skeleton: SK_side / SK_front / SK_base sketches, points P_j1…P_tcp, axes AX_z, AX_j2, AX_j3, AX_j5. Safe to rerun: it only verifies if the skeleton already exists. |
| `02_servos.py` | 2 | Creates the link components (base_link, link1…link6) and 7 servo envelopes from the STEP numbers. Each envelope is placed by a fixed rotation plus a Move feature whose translation is a parameter expression. It sets density = real mass / volume, and reports horn-axis error, masses and static interference. Safe to rerun: it skips servos that already exist. |
| `elbow_clearance.py` | 2 | Sandbox analysis (not Fusion): J3 range vs l_34 |
| `arm6lib.py` | – | Shared helpers for 03+: TemporaryBRep primitives (box, cyl, convex prism, belt hull, shell), named Base Features, materials, interference, masses, combine-cut |
| `03_base_turret.py` | 3 / v2 | base_link (shell, 6810 tower, M5 bosses, adapter tray, J1 riser) + link1 turret (puck, cheeks, 688s, slotted 685 carrier, **v2 structural motor pod + belt guard**, 36T, belt) + J2 shaft and 72T (link2). Stage 2: plinth, badge flat, LED, deck ring, −X cable exit, J2 caps, accent band |
| `04_upper_arm_elbow.py` | 4 / v2 | link2 hub (**v2: bolted steel clamp collar**), tube, cradle, tabs, 8 mm elbow chamfer + link3 U-bracket (**v2: MR106 idle support, −Y plate outboard of the J3 plug**). Stage 2: rounded 42×30 tube, Ø52 elbow drum, Ø56 J3 caps, rounded J4 cover |
| `05_forearm_wrist.py` | 5 / v2 | link4 plate, tube, yoke, J5 cradle, 684 arm + link5 walls, floor, pin; spherical-wrist measurement. Stage 2: round plate + J4 collar, rounded 33×27 tube, rounded J5 pod, J5 caps, link5 end walls |
| `06_gripper.py` | 6 / v2 | link6 base, servo mount, pinion, rack box (**v2: −X rack keepers**), camera + finger_l / finger_r with TPU V-pads; TCP check. Stage 2: servo cover, camera hood |
| `07_cables.py` | 7 | Connector windows + upper-arm cable holes (Combine cuts). Rerun after any of 03–06. |
| `08_joints.py` | 8 | As-built joints j1–j6 + sliders, limits (j5 reduced to ±110), sign check |
| `08b_sweep.py` | 8 | Drives joints through a list of poses and runs interference checks (pass `JOBS`) |
| `09_styling.py` | v2 B | Palette appearances + `arm6/role` per body, "arm6" badge text, volume-checked R1.5 fillets (`STEPS` = clear, roles, badge, fillet:<link>) |
| `10_selfcollision_map.py` | v2 C | 1350-pose self-collision grid via the as-built joints (`CHUNK` = (a, b), then `MERGE`) → `description\selfcollision_map.json` |
| `11_export_urdf.py` | 11 / v2 | Own exporter: inertials from Fusion, as-built joint origins and limits. v2: visual meshes split by role (`<link>_shell/_joint/_accent.stl`, one `<visual>` + material each) + `<link>_col.stl`; backs up the old export to `description_phase2` once |
| `12_renders.py` | v2 D | 1920×1080 viewport renders (iso/front/side/picking/reaching/gripper) + optional ray-traced `startLocalRender` → `Documents\arm6\renders` |
| `view.py` | – | Screenshot helper (show links, hide skeleton, camera) |

**Rebuild order:** 00 → 01 → 02 → 03 → 04 → 05 → 06 → 07 → 08 → 09 → (10) → 11 → 12. `v2_stage` (user parameter) = 1 gives the Block A geometry, 2 the styled v2. Clear `M9_` and `M7_` before rerunning any of 03–06; 07 re-applies materials (`fix_materials`), 09 must run after 07. Scripts 03–07 rebuild their own `M<n>_` Base Features from the current parameters, so after a parameter change rerun 03 onward. Clear `M7_` before rerunning any of 03–06, because 07 cuts their bodies.
**MCP runner pattern:** each script lives in the linked folder. A small runner checks the md5 of the files, then `exec`s them and calls `run()`. The staging area can lag a few seconds after a copy, so always check the hash before running.

## Notes

- The MCP runs each script as a single transaction. If the script raises, everything rolls back. To test a parameter change without leaving a trace, change it, read the result, then `raise`.
- `ConstructionAxisInput.setByLine` takes an InfiniteLine3D, so use `setByEdge` for sketch lines.
- `addMidPoint` fails while `sketch.isComputeDeferred = True`, so don't defer sketches that use it.
- `design_params.yaml` line `j2_belt` contained `36T motor : 72T joint`, which is invalid YAML. The value is now quoted; nothing else changed.
- Servo shape constants are read once, at build time. If you change `srv_*`, rerun `02_servos.py` on a fresh design. Placement parameters (`z_j*`, `m2_*`, `j3_hy`, `j5_hy`, `g_*`) update live.
- `analyzeInterference` needs occurrence proxies: `body.createForAssemblyContext(occ)`.
- Material density is set via `materialProperties.itemById('structural_Density').value` in kg/m³.
- Fusion scripts can read the user's local files directly. That's how the STEP on the Desktop was imported, with no device staging.
- Angle user parameters are already in radians (`param.value`). Don't wrap them in `radians()` again: joints with ±3° limits silently refuse values.
- STL export via the API writes nothing for an occurrence or component. Export each body (assembly proxy) and merge, as `11_export_urdf.py` does.
- `getXYZMomentsOfInertia()` gives the inertia about the world origin, in kg·cm², order (xx, yy, zz, xy, yz, xz), tensor sign convention.
- As-built slider joints ignore `CustomJointDirection`. Use joint geometry on a sketch line instead: its direction becomes the primary (Z) axis.
- The Fusion API exposes no Simulation/FEA study.
- **v2 lessons.** Deleting earlier timeline features resets Base-Feature body materials to the component default (Steel); `fix_materials()` re-applies them by body name. Fusion can report a "healthy" fillet that has deleted most of a thin-walled body, so 09 keeps a fillet only if the body stays one lump and the volume drop fits the fillet bound. `clear_prefix` deletes in reverse timeline order. Text glyphs extrude as separate bodies (disjoint glyphs cannot be joined). Long scripts (the export, about 90 s) outlive the 60 s MCP timeout but still finish in Fusion; check the output files.
- The API can ray-trace: `design.renderManager.rendering.startLocalRender(path, camera)`.
- **v2.1.** The racks are placed by `rack_span`, not `finger_w`, so the finger plates can be widened freely. The badge text is `BADGE_TEXT` in 09 and the URDF robot name is `ROBOT_NAME` in 11 (display name "Burgers"; files and components stay arm6). `12_renders.py` uses an orthographic camera and has a `arm6_v2_home` shot. Named poses live in `design_params.yaml` → `named_poses`; `m12_verify.py` turns them into MuJoCo keyframes.
- **v2.2 targeted rebuild of one link** (keeps every other fillet):
  1. `09` STEPS `["clear:link6", "clear:fingers"]`.
  2. `clear_prefix(root, "M7_conn_link6")`.
  3. `06`.
  4. `07` with `ONLY=["link6"]`.
  5. `09` STEPS `["roles", "fillet:fingers", "fillet:link6"]`.

  `11_export_urdf.py` also writes a fixed `wrist_cam` frame on link6, at the top centre of the camera lens block, Z along the optical axis.
