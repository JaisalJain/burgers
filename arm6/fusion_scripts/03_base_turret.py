"""03_base_turret.py - arm6 M3: base_link + link1 (turret), plus the J2 shaft and 72T pulley (link2).

Rerunnable: deletes its own Base Features (prefix "M3_") and rebuilds them from the current
user parameters. Requires 00_params.py, 01_skeleton.py and 02_servos.py to have run.

base_link: Ø base_dia shell (floor 3, wall 2.4, deck 3) with deck top at deck_z, 4x M5 on m5_pcd,
  cable exit slot, bus-adapter tray (45x30x15), J1 servo riser + shelf (M2 screws into the case
  bottom), bearing tower carrying the 6810 inner race (tower top = h_j1 + b1_w).
link1: drive puck bolted to the J1 horn (4x M3, Ø14 PCD, recess for the screw head), floor,
  6810 outer-race housing ring, two cheeks with 688 seats on the J2 axis, slotted outboard
  685 carrier for the 36T motor pulley (tensioner ±tens along the belt line), v2 structural
  motor pod + belt guard (box around the motor, 3 mm end wall screwed to the case bottom through
  ±tens slots), 36T pulley, stub shaft, GT2-10 belt (visual), 6810 outer race and bearings (steel).
Joint sweeps are done by 08b_sweep.py (as-built joints), not here.
link2 (M3 part): J2 shaft Ø8 and the 72T pulley (aluminium).
"""
import sys, os, importlib, json, math
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)

PFX = "M3_"


def run(context):
    des = L.design()
    root = des.rootComponent
    pv = L.params(des)
    M = L.std_materials(des, pv)
    L.clear_prefix(root, PFX)

    # ---------------- parameters ----------------
    hj1, zj2 = pv("h_j1"), pv("z_j2")
    R = pv("base_dia") / 2.0
    w, bw = pv("wall"), pv("boss_wall")
    deck = pv("deck_z")
    tf, tft = pv("tfloor_z"), pv("tfloor_t")
    b1i, b1o, b1w = pv("b1_id") / 2, pv("b1_od") / 2, pv("b1_w")
    b2i, b2o, b2w = pv("b2_id") / 2, pv("b2_od") / 2, pv("b2_w")
    boi, boo, bow = pv("bo_id") / 2, pv("bo_od") / 2, pv("bo_w")
    ct, ci = pv("cheek_t"), pv("cheek_in")
    mx, mz, mhy = pv("m2_x"), pv("m2_z"), pv("m2_hy")
    by, pw = pv("belt_y"), pv("pulley_w")
    rp1, rp2 = pv("r_p1"), pv("r_p2")
    tens, cd = pv("tens"), pv("cable_d")
    s_bot, s_near, s_far, s_wid = pv("srv_bot"), pv("srv_near"), pv("srv_far"), pv("srv_wid")
    hub_half = pv("ua_y") / 2.0
    py0, py1 = by - pw / 2, by + pw / 2           # pulley span (motor side = py0 = horn face)
    S2 = pv("v2_stage") >= 2                       # v2 Block B styling on
    ctv = pv("cover_t")

    # belt-line direction (motor shaft -> J2 axis) in XZ
    dx, dz = 0 - mx, zj2 - mz
    cbelt = math.hypot(dx, dz)
    ux, uz = dx / cbelt, dz / cbelt

    # ================= base_link =================
    tower_ir = 22.0                      # cable annulus outer radius (puck r 11 inside)
    tower_or = b1i                       # 6810 bore seat
    race_top = hj1 + b1w
    base = L.cylax("z", (0, 0), R, 0, deck)
    L.sub(base, L.cylax("z", (0, 0), R - w, 3.0, deck - 3.0))
    L.sub(base, L.cylax("z", (0, 0), tower_ir, deck - 4, deck + 1))
    # J1 servo case cut-out in the deck (case top reaches 58.3)
    L.sub(base, L.box(-s_far - 0.5, s_near + 0.5, -s_wid / 2 - 0.5, s_wid / 2 + 0.5, deck - 4, deck + 1))
    # bearing tower + shoulder under the inner race
    tower = L.tubeax("z", (0, 0), tower_or, tower_ir, deck, race_top)
    L.union(tower, L.tubeax("z", (0, 0), tower_or + 2.5, tower_or, deck, hj1))
    L.union(base, tower)
    # 4x M5 bosses + holes + deck access holes
    for k in range(4):
        a = math.radians(45 + 90 * k)
        cx, cy = pv("m5_pcd") / 2 * math.cos(a), pv("m5_pcd") / 2 * math.sin(a)
        L.union(base, L.cylax("z", (cx, cy), 6.0, 0, 8.0))
        L.sub(base, L.cylax("z", (cx, cy), 2.75, -1, 9.0))
        L.sub(base, L.cylax("z", (cx, cy), 5.5, deck - 4, deck + 1))
    # cable exit slot 20 x 12 (+Y side in Phase 2, -X side in v2 styling: the badge and LED face +X)
    exit_slot = L.box(-R - 5, -R + 5, -10, 10, 5, 17) if S2 else L.box(-10, 10, R - 5, R + 5, 5, 17)
    L.sub(base, L.copy(exit_slot))
    # J1 servo riser (walls to z 35) + shelf under the case (M2 screws, bump + idle-boss cut-outs)
    z_case_bot = hj1 - s_bot
    rx0, rx1, ry = -s_far - 0.3, s_near + 0.3, s_wid / 2 + 0.3
    riser = L.shell_box(rx0 - w, rx1 + w, -ry - w, ry + w, 3.0, 35.0, w, ("z-", "z+"))
    shelf = L.box(rx0 - w, rx1 + w, -ry - w, ry + w, z_case_bot - 0.3 - w, z_case_bot - 0.3)
    bump_x0, bump_x1 = -29.9 - 0.5, -19.9 + 0.5      # J1 frame: L x -> -X
    L.sub(shelf, L.box(bump_x0, bump_x1, -9.7, 9.7, 0, 60))
    L.sub(shelf, L.cylax("z", (0, 0), pv("idle_boss_d") / 2 + 0.5, 0, 60))
    for xh in (-pv("mh_bot_x1"), -pv("mh_bot_x2")):
        for yh in (-pv("mh_y"), pv("mh_y")):
            L.sub(shelf, L.cylax("z", (xh, yh), 1.1, 0, 60))
    L.union(riser, shelf)
    # bus-adapter tray 45 x 30 x 15 (inner) on the floor, +X side
    tray = L.shell_box(15.5 - 2, 60.5 + 2, -15 - 2, 15 + 2, 3.0, 18.0, 2.0, ("z-", "z+"))
    L.union(base, riser, tray)
    inner_race = L.tubeax("z", (0, 0), tower_or + 2.0, tower_or, hj1, race_top)
    base_items = []
    if S2:
        # graphite plinth: the lower 18 mm of the wall as its own body, 3 mm bottom chamfer (2 mm in)
        zp = 18.0
        plinth = L.union(L.cone((0, 0, 0), R - 2.0, (0, 0, 3.0), R), L.cylax("z", (0, 0), R, 3.0, zp))
        L.sub(plinth, L.cylax("z", (0, 0), R - w, -1, zp + 1), L.copy(exit_slot))
        L.sub(base, L.tubeax("z", (0, 0), R + 1, R - w, -1, zp))
        L.union(base, L.tubeax("z", (0, 0), R - w, R - w - ctv, 3.0 - 0.01, zp + 0.01))   # inner 1.6 wall keeps the shell one piece
        L.sub(base, L.copy(exit_slot))
        # flat badge on +X (x badge_x, |y| <= 21, z 24..46) with an inner pad so the wall stays 2.9 mm
        bxf = pv("badge_x")
        L.sub(base, L.box(bxf, R + 1, -21, 21, 24, 46))
        L.union(base, L.box(bxf - 2.9, bxf, -20, 20, 24, 46))
        # status LED window (Ø5) above the badge + accent lens flush with the skirt
        led_z = 52.0
        L.sub(base, L.cylax("x", (0, led_z), 2.5, R - w - 1, R + 1))
        lens = L.inter(L.cylax("x", (0, led_z), 2.45, R - w - 0.5, R + 1), L.cylax("z", (0, 0), R - 0.05, 0, 100))
        # graphite deck ring r 36..44 inlaid flush in the deck top
        L.sub(base, L.tubeax("z", (0, 0), 44.0, 36.0, deck - 1.0, deck + 1.0))
        deck_ring = L.tubeax("z", (0, 0), 44.0, 36.0, deck - 1.0, deck)
        base_items = [("base_plinth", plinth, M["petg"]), ("led_lens", lens, M["petg"]), ("deck_ring", deck_ring, M["petg"])]

    ob = L.occ_of(root, "base_link")
    L.add_bodies(ob.component, PFX + "base_link", [
        ("base_shell", base, M["petg"]),
        ("b6810_inner", inner_race, M["steel"]),
    ] + base_items)

    # ================= link1 (turret) =================
    ring_ir = b1o                                   # outer race seat
    turret = L.tubeax("z", (0, 0), ring_ir + 3.0, ring_ir, hj1, tf)
    L.union(turret, L.cylax("z", (0, 0), ring_ir + 3.0, tf, tf + tft))
    # drive puck on the J1 horn + column to the floor
    puck = L.cylax("z", (0, 0), 11.0, hj1, hj1 + 3.0)
    L.union(puck, L.cylax("z", (0, 0), 8.0, hj1 + 3.0, tf))
    L.sub(puck, L.horn_holes("z", (0, 0), hj1 - 1, hj1 + 4, recess=(hj1 - 1, hj1 + pv("horn_screw_up") + 0.3)))
    L.union(turret, puck)
    # cable hole through the floor, inside the tower annulus (r 11..22)
    L.sub(turret, L.cylax("z", (16.0, 0), cd / 2, tf - 1, tf + tft + 1))
    # cheeks
    cz0 = tf
    for sgn in (1, -1):
        y0, y1 = sgn * ci, sgn * (ci + ct)
        ch = L.box(-20, 20, y0, y1, cz0, zj2)
        L.union(ch, L.cylax("y", (0, zj2), b2o + bw + 3.0, min(y0, y1), max(y0, y1)))
        if sgn < 0:
            # outboard boss for the motor pulley (slotted carrier), clipped above the race
            boss_r = 7.6 + tens + bw
            boss = L.cylax("y", (mx, mz), boss_r, min(y0, y1), max(y0, y1))
            if mx < -20:  # bridge the boss to the cheek
                L.union(boss, L.prism("y", [(mx, mz - boss_r), (-20, cz0), (-20, zj2), (mx, mz + boss_r)],
                                      min(y0, y1), max(y0, y1)))
            L.sub(boss, L.box(-200, 200, -200, 200, -100, race_top + 0.5))
            L.union(ch, boss)
            # tensioner slot for the carrier
            L.sub(ch, L.hull2("y", (mx - tens * ux, mz - tens * uz), 7.6, (mx + tens * ux, mz + tens * uz), 7.6,
                              min(y0, y1) - 1, max(y0, y1) + 1))
        # 688 seat (outer side) + shaft clearance
        ya, yb = (ci + ct - b2w, ci + ct + 1) if sgn > 0 else (-(ci + ct) - 1, -(ci + ct - b2w))
        L.sub(ch, L.cylax("y", (0, zj2), b2o, ya, yb))
        L.sub(ch, L.cylax("y", (0, zj2), b2i + 0.75, min(y0, y1) - 1, max(y0, y1) + 1))
        L.union(turret, ch)
    # v2 A4: structural motor pod (replaces the Phase 2 skirt + plate L-bracket, which bent in the
    # 2.4 mm skirt). Closed 1.6 mm box around the J2 STS3250 (tensioner travel included), 3 mm end
    # wall on the case bottom (4x M2 slots +/-tens, swept bump window, idle-boss slot), fused to the
    # -Y cheek; the belt guard (hull of both pulleys, 1.5 mm clear) shares its walls.
    tx, tz = tens * ux, tens * uz
    case_bot_y = mhy - s_bot                          # -71.6 (case bottom plate)
    ew1 = case_bot_y - 0.3                            # end wall inner face
    ew0 = ew1 - 3.0
    cx0, cx1 = mx - s_near - abs(tx) - 0.5, mx + s_far + abs(tx) + 0.5
    cz0_, cz1_ = mz - s_wid / 2 - abs(tz) - 0.5, mz + s_wid / 2 + abs(tz) + 0.5
    yg_in, yg_out = py0 - 1.5, py0 - 1.5 - ctv       # guard outer wall (1.5 off the 72T hub face)
    gi = [("c", (0, zj2), rp2 + 1.6 + 1.5), ("c", (mx - tx, mz - tz), rp1 + 1.6 + 1.5)]
    go = [("c", (0, zj2), rp2 + 1.6 + 1.5 + ctv), ("c", (mx - tx, mz - tz), rp1 + 1.6 + 1.5 + ctv)]
    pod = L.box(cx0 - ctv, cx1 + ctv, ew0, -(ci + ct), cz0_ - ctv, cz1_ + ctv)
    L.union(pod, L.hull_shapes("y", go, yg_out, -(ci + ct), nseg=96))
    L.sub(pod, L.box(cx0, cx1, ew1, -(ci + ct) + 1, cz0_, cz1_))
    L.sub(pod, L.hull_shapes("y", gi, yg_in, -(ci + ct) + 1, nseg=96))
    # end-wall cut-outs: bump window swept over the tensioner travel, idle-boss slot, M2 slots
    bxa, bxb, bza, bzb = mx + 19.9 - 0.5, mx + 29.9 + 0.5, mz - 9.7, mz + 9.7
    L.sub(pod, L.hull_shapes("y", [("r", bxa - tx, bxb - tx, bza - tz, bzb - tz), ("r", bxa + tx, bxb + tx, bza + tz, bzb + tz)],
                             ew0 - 1, ew1 + 1))
    L.sub(pod, L.hull2("y", (mx - tx, mz - tz), pv("idle_boss_d") / 2 + 0.5, (mx + tx, mz + tz), pv("idle_boss_d") / 2 + 0.5,
                       ew0 - 1, ew1 + 1))
    for lx in (pv("mh_bot_x1"), pv("mh_bot_x2")):
        for ly in (-pv("mh_y"), pv("mh_y")):
            sx, sz = mx + lx, mz - ly            # J2 frame: L x -> +X, L y -> -Z
            L.sub(pod, L.hull2("y", (sx - tx, sz - tz), 1.1, (sx + tx, sz + tz), 1.1, ew0 - 1, ew1 + 1))
    # keep clear of the 6810 races / base tower
    L.sub(pod, L.cylax("z", (0, 0), ring_ir + 0.01, -10, tf))
    L.union(turret, pod)
    # keep the floor / ring clear of the belt and both pulleys (1.5 mm, same hull as the guard cavity)
    L.sub(turret, L.hull_shapes("y", gi, py0 - 0.5, -(ci + ct) - 0.5, nseg=96))
    # carrier + bearings + pulley + belt
    cy0, cy1 = -(ci + ct), -ci
    carrier = L.cylax("y", (mx, mz), 7.5, cy0, cy1)
    L.sub(carrier, L.cylax("y", (mx, mz), boo, cy0 - 1, cy0 + bow))
    L.sub(carrier, L.cylax("y", (mx, mz), boi + 0.75, cy0 - 1, cy1 + 1))
    b685 = L.tubeax("y", (mx, mz), boo, boi + 0.5, cy0, cy0 + bow)
    stub = L.cylax("y", (mx, mz), boi, by + pw / 2 - 0.5, cy0 + bow)   # from the pulley face into the 685
    belt_half = 5.0
    rim1 = L.cylax("y", (mx, mz), rp1 - 0.65, by - belt_half - 0.5, by + belt_half + 0.5)
    L.union(rim1, L.cylax("y", (mx, mz), rp1 + 1.6, by + belt_half + 0.5, by + belt_half + 1.5))
    L.union(rim1, L.cylax("y", (mx, mz), rp1 + 1.6, by - belt_half - 1.5, by - belt_half - 0.5))
    L.union(rim1, L.cylax("y", (mx, mz), 8.0, py0, by - belt_half - 1.5))
    belt = L.hull2("y", (mx, mz), rp1 + 0.85, (0, zj2), rp2 + 0.85, by - belt_half, by + belt_half)
    L.sub(belt, L.hull2("y", (mx, mz), rp1 - 0.55, (0, zj2), rp2 - 0.55, by - belt_half - 1, by + belt_half + 1))
    outer_race = L.tubeax("z", (0, 0), ring_ir, ring_ir - 2.0, hj1, race_top)
    b688 = []
    for sgn in (1, -1):
        ya, yb = (ci + ct - b2w, ci + ct) if sgn > 0 else (-(ci + ct), -(ci + ct - b2w))
        b688.append(L.tubeax("y", (0, zj2), b2o - 0.5, b2i + 0.5, ya, yb))

    l1_items = []
    if S2:
        # J2 round hub look: graphite Ø54 caps on the +Y cheek and on the belt-guard face (the -Y cap
        # is trimmed where the motor box stands proud of the guard), accent band on the turret ring
        cap_p = L.tubeax("y", (0, zj2), pv("hub_r23"), b2o + 0.5, ci + ct, ci + ct + ctv)
        cap_n = L.cylax("y", (0, zj2), pv("hub_r23"), yg_out - ctv, yg_out)
        L.sub(cap_n, L.box(cx0 - ctv - 0.01, cx1 + ctv + 0.01, yg_out - ctv - 1, yg_out + 1, cz0_ - ctv - 0.01, cz1_ + ctv + 0.01))
        band = L.tubeax("z", (0, 0), ring_ir + 3.6, ring_ir + 3.0, hj1 + 0.5, hj1 + 2.5)   # under the guard (z >= 62.7)
        l1_items = [("j2_cap_pY", cap_p, M["petg"]), ("j2_cap_nY", cap_n, M["petg"]), ("accent_band", band, M["petg"])]
    o1 = L.occ_of(root, "link1")
    L.add_bodies(o1.component, PFX + "link1", [
        ("turret", turret, M["petg"]),
        ("ob_carrier", carrier, M["petg"]),
        ("b685_outboard", b685, M["steel"]),
        ("stub_shaft_5", stub, M["steel"]),
        ("pulley_36T", rim1, M["alu"]),
        ("belt_GT2_10", belt, M["rubber"]),
        ("b6810_outer", outer_race, M["steel"]),
        ("b688_pY", b688[0], M["steel"]),
        ("b688_nY", b688[1], M["steel"]),
    ] + l1_items)

    # ================= link2 (M3 part): J2 shaft + 72T pulley =================
    shaft = L.cylax("y", (0, zj2), b2i, py0, ci + ct)
    p72 = L.tubeax("y", (0, zj2), rp2 - 0.65, 20.5, by - belt_half - 0.5, by + belt_half + 0.5)
    L.union(p72, L.tubeax("y", (0, zj2), rp2 + 1.6, 20.5, by + belt_half + 0.5, by + belt_half + 1.5))
    L.union(p72, L.tubeax("y", (0, zj2), rp2 + 1.6, 20.5, by - belt_half - 1.5, by - belt_half - 0.5))
    L.union(p72, L.tubeax("y", (0, zj2), 21.0, b2i, by - 1.5, by + 1.5))
    L.union(p72, L.tubeax("y", (0, zj2), 8.0, b2i, py0, py1 - 0.5))
    o2 = L.occ_of(root, "link2")
    L.add_bodies(o2.component, PFX + "link2", [
        ("shaft_J2", shaft, M["steel"]),
        ("pulley_72T", p72, M["alu"]),
    ])

    # ================= checks =================
    rep = {"belt_c_geom": round(cbelt, 3), "belt_c_param": round(pv("c_belt"), 3),
           "pitch_r": [round(rp1, 3), round(rp2, 3)], "ratio": round(rp2 / rp1, 4),
           "pulley_gap_mm": round(cbelt - (rp1 + 1.6) - (rp2 + 1.6), 2)}
    rep["interference"] = L.interference(des, root)
    rep["link_mass"] = L.link_mass(root)
    rep["link1_bodies_g"] = L.body_masses(o1.component)
    rep["link2_bodies_g"] = L.body_masses(o2.component)
    print(json.dumps(rep))

