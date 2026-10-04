"""04_upper_arm_elbow.py - arm6 M4: link2 (upper arm) + link3 (elbow U-bracket).

Rerunnable: deletes its own Base Features (prefix "M4_") and rebuilds from user parameters.
link2: hollow shoulder hub on the J2 shaft (between the cheeks), 40 x 30 x 2.4 tube, elbow cradle
  holding the J3 STS3250 (side walls on +/-X up to the J3 axis, floor under the far end, 4 tabs
  with M2 screws into the case's far mounting holes).
link3: U-bracket. The +Y plate is bolted to the J3 horn (4x M3, Ø14 PCD, recess for the screw
  head). The -Y plate is bolted to the STS3250 idle disc, which turns on the idle boss through
  the servo's own bearing. A raised pad clears the case bump. Floor + cradle carry the J4 STS3215
  (horn face z_j4, body toward -X) with 4x M2 into the case bottom.
v2: A1 steel clamp collar + bolted hub, A2 MR106 idle support and -Y plate outboard of the J3 plug.
Joint sweeps: 08b_sweep.py.
"""
import sys, os, importlib, json, math
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)
import adsk.core

PFX = "M4_"


def run(context):
    des = L.design()
    root = des.rootComponent
    pv = L.params(des)
    M = L.std_materials(des, pv)
    L.clear_prefix(root, PFX)

    zj2, zj3, zj4 = pv("z_j2"), pv("z_j3"), pv("z_j4")
    w, bw = pv("wall"), pv("boss_wall")
    ux, uy, ut = pv("ua_x") / 2, pv("ua_y") / 2, pv("ua_t")
    b2i = pv("b2_id") / 2
    hy = pv("j3_hy")                                  # J3 horn face (+Y)
    s_top, s_topn, s_bot, s_botn = pv("srv_top"), pv("srv_top_near"), pv("srv_bot"), pv("srv_bot_near")
    s_near, s_far, s_hw = pv("srv_near"), pv("srv_far"), pv("srv_wid") / 2
    idle_z = pv("idle_disc_z")
    g = 0.3                                           # fit gap around servo cases

    # ===================== link2 =====================
    # shoulder hub (v2 A1): hollow drum between the cheeks (|y| <= hub_hy), 4 mm -Y end wall with
    # 4x M3 on j2_collar_pcd for the steel clamp collar flange, shaft holes with 0.2 clearance, and an
    # access hole under the collar's clamp screw. The Phase 2 PETG sleeve + D-flat is gone.
    hr, hub_hy, hw = 16.0, 12.8, w
    ew = 4.0                                          # -Y end wall
    pcd = pv("j2_collar_pcd") / 2
    hub = L.cylax("y", (0, zj2), hr, -hub_hy, hub_hy)
    L.sub(hub, L.cylax("y", (0, zj2), hr - hw, -hub_hy + ew, hub_hy - hw))
    L.sub(hub, L.cylax("y", (0, zj2), b2i + 0.2, -hub_hy - 1, hub_hy + 1))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        L.sub(hub, L.cylax("y", (pcd * math.cos(a), zj2 + pcd * math.sin(a)), 1.6, -hub_hy - 1, -hub_hy + ew + 0.5))
    y_clamp = -hub_hy + ew + 2.0 + 4.0               # middle of the collar sleeve
    L.sub(hub, L.cylax("z", (0, y_clamp), 3.0, zj2 - hr - 1, zj2 - hr + hw + 1))
    # steel clamp collar: flange (r 13, 2 mm, 4x M3 tapped) + clamp sleeve (r 7, 8 mm) on the D-flat shaft
    fy0, fy1 = -hub_hy + ew, -hub_hy + ew + 2.0
    collar = L.tubeax("y", (0, zj2), 13.0, b2i, fy0, fy1)
    L.union(collar, L.tubeax("y", (0, zj2), 7.0, b2i, fy1, fy1 + 8.0))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        L.sub(collar, L.cylax("y", (pcd * math.cos(a), zj2 + pcd * math.sin(a)), 1.25, fy0 - 1, fy1 + 1))
    # tube from above the collar screws (r pcd at 45 deg + head) to the cradle floor
    z_case_far = zj3 - s_far                          # J3 case far end (body points down)
    z_floor1 = z_case_far - g
    z_floor0 = z_floor1 - w
    zt0 = zj2 + 12.0
    S2 = pv("v2_stage") >= 2
    ctv = pv("cover_t")
    ch = pv("j3_chamf")
    zt = z_floor1
    if S2:
        # v2 B: rounded tube ua2 (42 x 30, r 6, 2.7 wall; I >= the Phase 2 40 x 30 x 2.4 tube) with the
        # same 8 mm 45-deg +X top chamfer, built as outer envelope minus offset cavity
        ux, uy, ut, ur = pv("ua2_x") / 2, pv("ua2_y") / 2, pv("ua2_t"), pv("ua2_r")
        K = ux - ch + zt                              # chamfer plane x + z = K
        def chamfer_cut(k):
            return L.prism("y", [(k - zt - 5, zt + 5), (ux + 5, zt + 5), (ux + 5, k - ux - 5)], -uy - 5, uy + 5)
        tube = L.rrect("z", 0, 0, 2 * ux, 2 * uy, ur, zt0, z_floor1)
        L.sub(tube, chamfer_cut(K))
        cav = L.rrect("z", 0, 0, 2 * (ux - ut), 2 * (uy - ut), max(ur - ut, 0.5), zt0 + ut, z_floor0)
        L.sub(cav, chamfer_cut(K - ut * math.sqrt(2)))
        L.sub(tube, cav)
    else:
        tube = L.shell_box(-ux, ux, -uy, uy, zt0, z_floor0 + 0.01, ut, ("z-", "z+"))
        L.union(tube, L.box(-ux, ux, -uy, uy, zt0, zt0 + ut))          # bottom cap
        L.union(tube, L.box(-ux, ux, -uy, uy, z_floor0, z_floor1))      # cradle floor / tube top cap
    # cradle side walls (+/-X faces of the case), up to the J3 axis
    case_y0, case_y1 = hy - s_bot, hy - s_top                        # -15.9 .. 15.9
    for sgn in (1, -1):
        L.union(tube, L.box(sgn * (s_hw + g), sgn * (s_hw + g + w), case_y0, case_y1, z_floor0, zj3))
    # tabs on the +/-Y faces, outside the rib (|x|<=7) and bump (|x|<=9.2), with M2 holes
    mh_y = pv("mh_y")
    for sgn in (1, -1):
        for side, yface, lx in ((1, case_y1, pv("mh_top_x2")), (-1, case_y0, pv("mh_bot_x2"))):
            zh = zj3 - lx
            tab = L.box(sgn * 9.7, sgn * (s_hw + g + w), yface, yface + side * 2.0, z_floor0, zh + 3.5)
            L.sub(tab, L.cylax("y", (sgn * mh_y, zh), 1.1, yface - 3, yface + 3))
            L.union(tube, tab)
    if S2:
        # J3 elbow hub (covers the J3 servo): Ø52 drum (1.6 shell) on the 30.2-wide cradle, open ends,
        # y -26..17.2 (1.5 mm to the link3 +Y plate, 3 mm to the -Y plate); 1.6 floor under the overhang
        hy0, hy1 = -26.0, 17.2
        hxo = s_hw + g + w
        house = L.union(L.cylax("y", (0, zj3), 26.0, hy0, hy1), L.box(-hxo, hxo, hy0, hy1, zt - ctv, zj3))
        L.sub(house, L.union(L.cylax("y", (0, zj3), 26.0 - ctv, hy0 - 1, hy1 + 1),
                             L.box(-hxo + ctv, hxo - ctv, hy0 - 1, hy1 + 1, zt, zj3)))
        L.union(tube, house)
    # +X top-edge chamfer (j3_chamf at 45 deg) so the elbow reaches +135 with margin; slanted skin closes the tube
    L.sub(tube, L.prism("y", [(ux - ch - 0.1, zt + 0.1), (ux + 0.2, zt + 0.1), (ux + 0.2, zt - ch - 0.3)], -uy - 12, uy + 12))
    if not S2:
        o = ut * 0.7071
        L.union(tube, L.prism("y", [(ux - ch, zt), (ux, zt - ch), (ux - o, zt - ch - o), (ux - ch - o, zt - o)], -uy, uy))
    L.sub(tube, L.cylax("y", (0, zj2), hr - hw, -hub_hy + ew, hub_hy - hw))   # keep the hub cavity (collar flange) clear
    L.union(tube, hub)

    o2 = L.occ_of(root, "link2")
    L.add_bodies(o2.component, PFX + "link2", [("upper_arm", tube, M["petg"]), ("j2_collar", collar, M["steel"])])

    # ===================== link3 =====================
    zc_bot = zj4 - s_bot                              # J4 case bottom plate
    f1 = zc_bot - g
    f0 = f1 - w
    pl_t = 3.0
    yp0, yp1 = hy, hy + pl_t                          # +Y plate on the horn face
    # v2 A2: the -Y plate no longer bolts to the STS3250 idle disc (removed). link3 turns on the idle
    # boss through an MR106 (6x10x3); a hub ring carries it out to the -Y plate, which sits outboard of
    # the J3 connector + right-angle plug keep-out (L x 11.5..21.5, |L y| <= 6, 10 mm out of the case
    # bottom) with >= 3 mm clearance over the whole J3 range.
    case_bot = hy - s_bot                             # -15.9
    ko_y = case_bot - 10.0                            # keep-out outer face -25.9
    yn1 = ko_y - 3.1                                  # plate inner face -29.0
    yn0 = yn1 - pl_t
    yb1 = hy - idle_z + 2.1 + 0.3                     # bearing at the end of the idle boss (y -15.3..-18.3)
    yb0 = hy - pv("idle_boss_z")
    r_ear = 14.0
    plates = []
    for (a0, a1) in ((yp0, yp1), (yn0, yn1)):
        p = L.cylax("y", (0, zj3), r_ear, a0, a1)
        L.union(p, L.box(-r_ear, r_ear, a0, a1, zj3, f1))
        plates.append(p)
    ring = L.tubeax("y", (0, zj3), 7.5, 5.0, yb0, yb1)               # MR106 seat
    L.union(ring, L.tubeax("y", (0, zj3), 7.5, 3.6, yn1 - 0.01, yb0))   # shoulder ring to the plate
    L.union(plates[1], ring)
    mr106 = L.tubeax("y", (0, zj3), 5.0, 3.0, yb0, yb1)
    # horn bolt holes (+Y plate)
    L.sub(plates[0], L.horn_holes("y", (0, zj3), yp0 - 1, yp1 + 1, recess=(yp0 - 1, yp0 + pv("horn_screw_up") + 0.3)))
    # floor under the J4 case, spanning both plates; bump + idle-boss cut-outs; M2 holes
    fx0, fx1 = -s_far - g - w, s_near + g + w
    floor = L.box(fx0, fx1, yn0, yp1, f0, f1)
    L.sub(floor, L.box(-29.9 - 0.5, -19.9 + 0.5, -9.7, 9.7, f0 - 1, f1 + 1))
    L.sub(floor, L.cylax("z", (0, 0), pv("idle_boss_d") / 2 + 0.5, f0 - 1, f1 + 1))
    for lx in (pv("mh_bot_x1"), pv("mh_bot_x2")):
        for ly in (-mh_y, mh_y):
            L.sub(floor, L.cylax("z", (-lx, -ly), 1.1, f0 - 1, f1 + 1))
    l3_items = []
    if S2:
        # J4 cover: rounded cradle (2.4 wall for 20 mm, then 1.6) up to 1.5 mm under the link4 collar
        gr = 0.6                                       # 0.6 fit gap so the r 1.6 inner corners clear the case corners
        cw, chh = s_far + s_near + 2 * (gr + w), 2 * (s_hw + gr + w)
        cu = (s_near - s_far) / 2
        cradle = L.rrect_tube("z", cu, 0, cw, chh, 4.0, w, f1, f1 + 20.0)
        L.union(cradle, L.rrect_tube("z", cu, 0, cw, chh, 4.0, ctv, f1 + 20.0 - 0.01, zj4 - 1.5))
        # J3 round hub: plates grow to Ø54 with a 1.6 annulus on their outer faces + graphite cap rings r 20..27
        R3 = pv("hub_r23")
        L.union(plates[0], L.tubeax("y", (0, zj3), R3, r_ear - 0.01, yp1 - ctv, yp1))
        L.union(plates[1], L.tubeax("y", (0, zj3), R3, r_ear - 0.01, yn0, yn0 + ctv))
        cap_p = L.tubeax("y", (0, zj3), R3, 20.0, yp1, yp1 + ctv)
        cap_n = L.tubeax("y", (0, zj3), R3, 20.0, yn0 - ctv, yn0)
        l3_items = [("j3_cap_pY", cap_p, M["petg"]), ("j3_cap_nY", cap_n, M["petg"])]
    else:
        cradle = L.shell_box(-s_far - g - w, s_near + g + w, -(s_hw + g + w), s_hw + g + w, f1, f1 + 20.0, w, ("z-", "z+"))
    elbow = L.union(plates[0], plates[1], floor, cradle)
    o3 = L.occ_of(root, "link3")
    L.add_bodies(o3.component, PFX + "link3", [("elbow_bracket", elbow, M["petg"]), ("b_MR106", mr106, M["steel"])] + l3_items)
    idle = o3.component.bRepBodies.itemByName("idle_J3")
    if idle is not None and idle.isValid:
        L.remove_body(o3.component, idle, PFX + "rm_idle_J3")

    # ===================== checks =====================
    rep = {"interference_zero_pose": L.interference(des, root)}
    rep["link_mass"] = L.link_mass(root)
    rep["link2_bodies_g"] = L.body_masses(o2.component)
    rep["link3_bodies_g"] = L.body_masses(o3.component)
    print(json.dumps(rep))
