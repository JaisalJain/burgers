"""Generate 00_params.py (a Fusion script) from design_params.yaml.

Run in any Python with PyYAML (not inside Fusion, which lacks PyYAML):
    python gen_params.py design_params.yaml > 00_params.py
Then run 00_params.py in Fusion (Scripts and Add-Ins, or through the MCP).
Rerunning 00_params.py updates the expressions of existing parameters, so
changing the yaml and rerunning both scripts rebuilds the arm.

Three kinds of parameter:
  * read straight from the yaml (numbers)
  * parsed from yaml text fields (tube sections, belt teeth, PETG density),
    with asserts so a yaml edit can't silently break the parse
  * DERIVED: Fusion expressions of the above (frame heights, pitch radii)
CAD-detail parameters that the yaml does not specify (clearances, servo shaft
position, ...) are appended by later milestones in CAD_DETAIL below and marked
with their source.
"""
import re
import sys

import yaml

src = sys.argv[1] if len(sys.argv) > 1 else "design_params.yaml"
Y = yaml.safe_load(open(src, encoding="utf-8"))
K, J, A, S, G, B, MB = (Y["kinematics"], Y["joints"], Y["actuators"], Y["structure"],
                        Y["gripper"], Y["base"], Y["mass_budget_g"])

P = []  # (name, expression, unit, comment)


def add(name, expr, unit, comment):
    P.append((name, str(expr), unit, comment))


def num(rx, text, n=1):
    m = re.search(rx, str(text))
    assert m, f"yaml parse failed: /{rx}/ in {text!r}"
    return [float(g) for g in m.groups()][:n] if n > 1 else float(m.group(1))


# ---- kinematics (yaml.kinematics) ----
add("h_j1", K["h_j1"], "mm", "J1 output plane above table")
add("d1", K["d1"], "mm", "J2 axis above table")
add("a2", K["a2"], "mm", "J2 -> J3 (upper arm)")
add("a3", K["a3"], "mm", "J3 -> wrist centre")
add("l_34", K["l_34"], "mm", "J3 -> J4 roll interface")
add("l_56", K["l_56"], "mm", "wrist centre -> J6 flange")
add("d6", K["d6"], "mm", "wrist centre -> TCP (100..130)")
add("lat_off", K["lateral_offset_y"], "mm", "J1 axis lateral offset (must stay 0)")
assert K["spherical_wrist"] is True

# ---- derived frame heights (world Z, zero pose) ----
add("z_j1", "h_j1", "mm", "DERIVED J1 frame")
add("z_j2", "d1", "mm", "DERIVED J2 axis")
add("z_j3", "d1 + a2", "mm", "DERIVED J3 axis")
add("z_j4", "z_j3 + l_34", "mm", "DERIVED J4 interface")
add("z_wc", "z_j3 + a3", "mm", "DERIVED wrist centre / J5 axis")
add("z_j6", "z_wc + l_56", "mm", "DERIVED J6 flange")
add("z_tcp", "z_wc + d6", "mm", "DERIVED TCP")

# ---- joint limits (yaml.joints) ----
for j in ["j1", "j2", "j3", "j4", "j5", "j6"]:
    axis, lo, hi = J[j][0], J[j][1], J[j][2]
    add(f"{j}_lo", lo, "deg", f"{j} lower limit, axis {axis}")
    add(f"{j}_hi", hi, "deg", f"{j} upper limit, axis {axis}")
add("j2_ratio", J["j2"][4], "", "J2 belt reduction")
g = J["gripper"]
add("grip_lo", g[1], "mm", "finger travel min (per finger)")
add("grip_hi", num(r"(\d+(?:\.\d+)?)", g[2]), "mm", "finger travel max (per finger)")

# ---- actuators ----
s15, s50 = A["STS3215-C018"], A["STS3250"]
for pre, s in (("s15", s15), ("s50", s50)):
    L, W, H = s["body_mm"]
    add(f"{pre}_L", L, "mm", "servo body length")
    add(f"{pre}_W", W, "mm", "servo body width")
    add(f"{pre}_H", H, "mm", "servo body height (along output shaft)")
    add(f"{pre}_mass", s["mass_g"], "", "servo mass, g")

# ---- mass budget (g, unitless) ----
for k, v in MB.items():
    name = "mb_" + (k.split("_")[0] if k.startswith("link") else "total")
    add(name, v, "", f"mass budget g: {k}")

# ---- structure (parsed from text) ----
add("rho_petg", num(r"density\s+([\d.]+)", S["material"]), "", "PETG density g/cm3")
x, y = num(r"(\d+(?:\.\d+)?)\s*\(X[^)]*\)\s*x\s*(\d+(?:\.\d+)?)", S["upper_arm_section"], 2)
add("ua_x", x, "mm", "upper arm tube X (bending plane)")
add("ua_y", y, "mm", "upper arm tube Y")
add("ua_t", num(r"([\d.]+)\s*wall", S["upper_arm_section"]), "mm", "upper arm wall")
x, y = num(r"(\d+(?:\.\d+)?)\s*\(X\)\s*x\s*(\d+(?:\.\d+)?)", S["forearm_section"], 2)
add("fa_x", x, "mm", "forearm tube X")
add("fa_y", y, "mm", "forearm tube Y")
add("fa_t", num(r"([\d.]+)\s*wall", S["forearm_section"]), "mm", "forearm wall")
add("wall_min", S["min_wall"], "mm", "min printed wall")
add("belt_w", num(r"GT2\s+(\d+)\s*mm", S["j2_belt"]), "mm", "J2 belt width")
z1, z2 = num(r"(\d+)T motor\s*:\s*(\d+)T joint", S["j2_belt"], 2)
assert z2 / z1 == J["j2"][4], "belt teeth disagree with j2 reduction"
add("belt_z1", z1, "", "motor pulley teeth")
add("belt_z2", z2, "", "joint pulley teeth")
add("gt2_pitch", 2, "mm", "GT2 tooth pitch (standard)")
add("r_p1", "belt_z1 * gt2_pitch / (2 * PI)", "mm", "DERIVED motor pulley pitch radius")
add("r_p2", "belt_z2 * gt2_pitch / (2 * PI)", "mm", "DERIVED joint pulley pitch radius")

# ---- gripper ----
add("grip_open", G["opening_mm"][1], "mm", "max opening")
add("finger_len", G["finger_length_mm"], "mm", "finger length")
add("cam_board", num(r"(\d+)x\d+\s*mm", G["wrist_camera"]), "mm", "wrist camera board size")
add("cam_off", num(r"offset ~(\d+)", G["wrist_camera"]), "mm", "camera axis offset from tool axis")
add("pinion_pd", G["pinion_pitch_dia_mm"], "mm", "gripper pinion pitch DIAMETER (pitch radius 10)")
add("pinion_r", "pinion_pd / 2", "mm", "DERIVED gripper pinion pitch radius")
assert G["pinion_pitch_dia_mm"] / 2 == num(r"pitch radius (\d+)", J["gripper"][4]), "pinion radius disagrees"

# ---- base ----
add("base_dia", B["footprint_diameter_mm"], "mm", "base footprint")

# ---- CAD detail (not in yaml; source noted) ----
# Servo geometry measured from Feetech STS3215 STEP (STS3215_03a v1.step, 2026-10-04).
# Servo local frame L: origin = output axis on the horn's outer face, +z = out of the horn,
# +x = from the output axis toward the body (far end), y completes a right-handed frame.
# The STS3250 has no STEP here. Per Feetech it shares the housing, so the same numbers are used
# (datasheet 45.22 x 24.72 x 35 vs 45.2 x 24.7 x 35). Its only modelled difference is mass, 74.5 g vs 55 g.
CAD_DETAIL = [
    ("ax_len", 80, "mm", "CAD: drawn length of pitch-axis lines in skeleton"),
    ("cable_min", 8, "mm", "handoff prompt: min cable passage through every joint"),
    # -- servo case (STEP) --
    ("srv_len", 45.4, "mm", "STEP: case length (datasheet 45.2)"),
    ("srv_wid", 24.8, "mm", "STEP: case width (datasheet 24.7)"),
    ("srv_near", 10.2, "mm", "STEP: output-shaft centre to NEAR end of case"),
    ("srv_far", "srv_len - srv_near", "mm", "STEP: output-shaft centre to FAR end (35.2)"),
    ("srv_shaft_y", 0, "mm", "STEP: shaft centre across the width (0 = centred)"),
    ("srv_top", 2.8, "mm", "STEP: horn face to case top plate (far 2/3 of case)"),
    ("srv_top_near", 4.3, "mm", "STEP: horn face to case top around the shaft (stepped)"),
    ("srv_rib", 1.7, "mm", "STEP: horn face to top of raised rib (L x 8.9..34.5, y +/-7)"),
    ("srv_bot", 34.6, "mm", "STEP: horn face to case bottom plate (case height 31.8)"),
    ("srv_bot_near", 33.1, "mm", "STEP: horn face to case bottom under the shaft end"),
    ("srv_bump", 36.4, "mm", "STEP: horn face to bottom bump (L x 19.9..29.9, y +/-9.2)"),
    ("srv_env_h", 35.1, "mm", "STEP: case envelope along shaft excl. horn (datasheet 35)"),
    # -- output horn (STEP) --
    ("horn_d", 20, "mm", "STEP: output horn diameter"),
    ("horn_t", 2.5, "mm", "STEP: horn disc thickness"),
    ("horn_hub_d", 9, "mm", "STEP: horn hub diameter"),
    ("horn_hub_t", 1.5, "mm", "STEP: horn hub height below disc"),
    ("horn_pcd", 14.0, "mm", "STEP: horn 4 holes dia 2.5 (M3 tap) on 9.9 mm square = 14.0 PCD"),
    ("horn_screw_up", 1.5, "mm", "STEP: centre screw head stands 1.5 proud of horn face (dia ~3.3)"),
    # -- idle (rear) shaft (STEP) --
    ("idle_boss_d", 6, "mm", "STEP: rear idle boss dia, coaxial with output"),
    ("idle_boss_z", 37.0, "mm", "STEP: horn face to end of idle boss"),
    ("idle_disc_d", 20, "mm", "STEP: rear idle disc dia (bore 6)"),
    ("idle_disc_t", 2.1, "mm", "STEP: rear idle disc thickness"),
    ("idle_disc_z", 36.4, "mm", "STEP: horn face to outer face of idle disc"),
    # -- case mounting holes (STEP): dia 1.5 pilot (M2 self-tap), 4.2 spot faces --
    ("mh_y", 10.25, "mm", "STEP: mounting holes at L y = +/-10.25 (20.5 apart)"),
    ("mh_top_x1", 8.3, "mm", "STEP: top-plate holes at L x = 8.3 and 29.0 (20.7 apart)"),
    ("mh_top_x2", 29.0, "mm", "STEP: top-plate holes, far pair"),
    ("mh_bot_x1", 8.3, "mm", "STEP: bottom-plate holes at L x = 8.3 and 32.8 (24.5 apart)"),
    ("mh_bot_x2", 32.8, "mm", "STEP: bottom-plate holes, far pair"),
    # -- masses (Phase 1 model) --
    ("horn_mass", 8, "", "Phase 1: horn + screws, g (belongs to the CHILD link)"),
    ("idle_disc_mass", 2, "", "CAD estimate: aluminium idle disc + screws, g"),
    # -- servo placement (CAD layout, milestone 2) --
    ("m2_x", -28, "mm", "CAD M3: J2 motor shaft X (behind J2 axis; was -24 in M2)"),
    ("m2_z", 81, "mm", "CAD M3: J2 motor shaft Z (was 76; raised so the slotted outboard-bearing boss clears the 6810 outer race)"),
    ("belt_y", -30, "mm", "CAD: J2 belt plane centre Y (outboard of -Y cheek)"),
    ("pulley_w", 14, "mm", "CAD: GT2-10 pulley width incl. flanges"),
    ("m2_hy", "belt_y - pulley_w / 2", "mm", "DERIVED J2 motor horn face Y"),
    ("c_belt", "sqrt(m2_x ^ 2 + (z_j2 - m2_z) ^ 2)", "mm", "DERIVED J2 belt centre distance"),
    ("j3_hy", 18.7, "mm", "CAD: J3 horn face Y (case centred on arm plane)"),
    ("l5_half", 15.9, "mm", "CAD M5: link5 half-width in Y (J6 case 12.4 + 0.5 gap + 3.0 wall for the horn screws; was 14.9)"),
    ("j5_hy", "-l5_half", "mm", "DERIVED J5 horn face Y (horn bolted to link5 -Y wall)"),
    ("g_base_t", 3, "mm", "CAD: gripper base plate thickness above J6 flange"),
    ("g_pin_up", 15, "mm", "CAD M6: pinion axis above base plate top (lower rack 4.5 + pinion r 10 + 0.5)"),
    ("g_hx", -6, "mm", "CAD M6: gripper servo horn face X (12 mm pinion x -6..+6, centred on the tool axis; was -4)"),
    ("g_z", "z_j6 + g_base_t + g_pin_up", "mm", "DERIVED gripper servo shaft / pinion axis Z"),
    # -- M3 base + turret --
    ("rho_steel", 7.85, "", "steel density g/cm3 (bearings, shafts)"),
    ("rho_alu", 2.70, "", "aluminium density g/cm3 (GT2 pulleys)"),
    ("b1_id", 50, "mm", "J1 bearing 6810 bore"),
    ("b1_od", 65, "mm", "J1 bearing 6810 OD"),
    ("b1_w", 7, "mm", "J1 bearing 6810 width"),
    ("b2_id", 8, "mm", "J2 bearings 688 bore (= J2 shaft dia)"),
    ("b2_od", 16, "mm", "J2 bearings 688 OD"),
    ("b2_w", 5, "mm", "J2 bearings 688 width"),
    ("bo_id", 5, "mm", "motor-pulley outboard bearing 685 bore"),
    ("bo_od", 11, "mm", "685 OD"),
    ("bo_w", 5, "mm", "685 width"),
    ("cheek_t", 6, "mm", "turret cheek thickness (688 seat 5 + 1 lip)"),
    ("cheek_in", 16, "mm", "turret cheek inner face |y| (hub 15 + 1 gap)"),
    ("deck_z", "h_j1 - 1 mm", "mm", "DERIVED base deck top (1 mm under turret)"),
    ("tfloor_z", "h_j1 + 8.5 mm", "mm", "DERIVED turret floor underside (clears bearing tower top h_j1+b1_w by 1.5)"),
    ("tfloor_t", 3, "mm", "turret floor thickness"),
    ("m5_pcd", 120, "mm", "baseplate bolts 4x M5 pitch circle"),
    ("tens", 3, "mm", "J2 belt tensioner travel +/- (motor + outboard bearing slots)"),
    ("wall", 2.4, "mm", "default printed wall"),
    ("boss_wall", 3, "mm", "min wall around bosses / bearing seats"),
    ("cable_d", 10, "mm", "cable hole dia (>= cable_min 8)"),
    # -- M4 --
    ("j3_chamf", 8, "mm", "CAD M4: 45deg chamfer on the upper-arm +X top edge (J3 +135 with ~3 deg margin)"),
    # -- M5 --
    ("b5_id", 4, "mm", "J5 idle-side bearing 684 bore (= pin dia)"),
    ("b5_od", 9, "mm", "684 OD"),
    ("b5_w", 4, "mm", "684 width"),
    ("yoke_drop", 53, "mm", "CAD M5: wrist centre to forearm yoke top (clears the link5 sweep radius ~52)"),
    # -- M6 gripper --
    ("pinion_w", 12, "mm", "CAD M6: pinion face width (upper rack on its -X half, lower rack on its +X half)"),
    ("rack_w", 5, "mm", "CAD M6: rack width (X)"),
    ("rack_h", 4.5, "mm", "CAD M6: rack height (Z) incl. teeth"),
    ("finger_t", 5, "mm", "CAD M6: finger plate thickness (Y)"),
    ("finger_w", 20, "mm", "v2.1: finger plate width (X), centred on the tool axis (was 11)"),
    ("rack_span", 11, "mm", "v2.1: rack pair outer span in X (= old finger_w; racks stay on the 12 mm pinion)"),
    ("pad_len", 35, "mm", "CAD M6: TPU pad length along the finger"),
    ("pad_t", 2, "mm", "CAD M6: TPU pad / pocket depth"),
    ("pad_w", 18, "mm", "v2.1: TPU pad width (was 9)"),
    ("grip_gap", 0.25, "mm", "CAD M6: pad face to tool axis at slider 0 (closed opening 0.5)"),
    ("cam_mass", 10, "", "CAD M6: wrist camera board + lens mass, g"),
    ("finger_col", 8, "mm", "CAD M9: finger_r column depth (Y); 5 mm gave 15 MPa at 6 N, 8 mm gives ~6 MPa"),
    # -- v2 (02c prompt): palette, covers, styled sections --
    ("col_shell_r", 237, "", "v2 palette shell #EDEDEA"), ("col_shell_g", 237, "", "v2"), ("col_shell_b", 234, "", "v2"),
    ("col_joint_r", 46, "", "v2 palette joint graphite #2E3135"), ("col_joint_g", 49, "", "v2"), ("col_joint_b", 53, "", "v2"),
    ("col_accent_r", 31, "", "v2 palette accent #1F6FEB"), ("col_accent_g", 111, "", "v2"), ("col_accent_b", 235, "", "v2"),
    ("cover_t", 1.6, "mm", "v2: cover / cosmetic shell wall (PETG 1.6-2.0)"),
    ("hub_r23", 28, "mm", "v2: J2/J3 round hub radius (dia 56, spec 52-58; covers the r 27.6 belt guard)"),
    ("hub_r5", 21, "mm", "v2: J5 round hub radius (dia 42, spec 40-44)"),
    ("ua2_x", 42, "mm", "v2: upper arm rounded tube X (>= Phase 2 40)"),
    ("ua2_y", 30, "mm", "v2: upper arm rounded tube Y"),
    ("ua2_r", 6, "mm", "v2: upper arm outer corner radius (>= 6)"),
    ("ua2_t", 2.7, "mm", "v2: upper arm wall (keeps I >= Phase 2 40x30x2.4)"),
    ("fa2_x", 33, "mm", "v2: forearm rounded tube X (>= 32)"),
    ("fa2_y", 27, "mm", "v2: forearm rounded tube Y (>= 26)"),
    ("fa2_r", 4, "mm", "v2: forearm outer corner radius (>= 4)"),
    ("fa2_t", 2.0, "mm", "v2: forearm wall (I >= Phase 2 32x26x2.0)"),
    ("j2_collar_pcd", 24, "mm", "v2 A1: J2 clamp-collar flange 4x M3 PCD"),
    ("badge_x", 67.0, "mm", "v2.1: base badge flat at x (chord +/-20.3 for the Burgers text)"),
    ("badge_txt_h", 7.0, "mm", "v2.1: badge text height"),
    ("v2_stage", 2, "", "v2 build stage: 1 = Block A fixes only, 2 = Block B styling on"),
]
for c in CAD_DETAIL:
    add(*c)

names = [p[0] for p in P]
assert len(names) == len(set(names)), "duplicate parameter name"

HEADER = '''"""00_params.py - GENERATED by gen_params.py from design_params.yaml. Do not hand-edit.
Creates or updates arm6 User Parameters in the active Fusion design.
"""
import adsk.core, adsk.fusion, json

PARAMS = %s


def _expr(expr, unit):
    # bare numbers get their unit appended; expressions (contain letters) are used as-is
    return expr if (not unit or any(c.isalpha() for c in expr)) else expr + ' ' + unit


def run(context):
    app = adsk.core.Application.get()
    if app.activeDocument.name.split(' v')[0] != 'arm6':
        raise RuntimeError('active document is not arm6: ' + app.activeDocument.name)
    des = adsk.fusion.Design.cast(app.activeProduct)
    up = des.userParameters
    made, changed = [], []
    for name, expr, unit, comment in PARAMS:
        want = _expr(expr, unit)
        p = up.itemByName(name)
        if p is None:
            up.add(name, adsk.core.ValueInput.createByString(want), unit, comment)
            made.append(name)
        else:
            if p.expression.replace(' ', '') != want.replace(' ', ''):
                p.expression = want
                changed.append(name)
            p.comment = comment
    print(json.dumps({'created': len(made), 'updated': changed, 'total': up.count}))
'''

body = "[\n" + "".join(f"    ({n!r}, {e!r}, {u!r}, {c!r}),\n" for n, e, u, c in P) + "]"
sys.stdout.write(HEADER % body)
