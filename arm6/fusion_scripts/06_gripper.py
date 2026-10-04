"""06_gripper.py - arm6 M6: link6 (gripper body) + finger_l / finger_r.

Rerunnable: deletes its own Base Features (prefix "M6_") and rebuilds from user parameters.
Layout (zero pose, fingers closed = slider 0, pad faces at y = +/-grip_gap):
- Base plate on the J6 horn (4x M3, Ø14 PCD, screw-head recess). Gripper STS3215 lies with its
  horn facing +X (pinion axis X at z = g_z) and its body toward -Y. Mount plate on the case
  bottom face (4x M2, bump + boss cut-outs) and a saddle under the case.
- Pinion m1 x 20T (pitch r = pinion_r, modelled as the pitch cylinder, OD 22), pinion_w wide,
  bolted to the servo horn. Upper rack (finger_l, -X half of the pinion) moves +Y to open,
  lower rack (finger_r, +X half) moves -Y. Fingers rise through slots in the rack-box cover.
  finger_r rises outside the pinion (|y| > 12) and bridges over the box to the tool axis.
- Fingers: finger_w x finger_t x finger_len plates, TPU pads (pad_t deep pocket, 90 deg V-groove)
  centred so mid-pad sits at z_wc + d6 on the tool axis.
- Wrist camera (32 x 32 board + 14 mm lens block), +X side, cam_off off-axis, looking +Z; v2.2: closed graphite
  housing (2.0 walls, board ledge, rib, -X USB slot) instead of two posts.
v2 A3: -X rack keepers (strip under the cover, rail on the base plate).
Checks: interference closed; TCP vs the pad centres. Finger travel sweeps: 08b_sweep.py.
"""
import sys, os, importlib, json, math
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)
import adsk.core, adsk.fusion

PFX = "M6_"


def vgroove_pad(x0, x1, y_face, y_back, z0, z1, depth):
    """TPU pad between y_face (gripping face) and y_back, with a 90 deg V-groove along Z."""
    pad = L.box(x0, x1, y_face, y_back, z0, z1)
    s = 1.0 if y_back > y_face else -1.0
    xc = (x0 + x1) / 2.0
    tri = L.prism("z", [(xc - depth, y_face - s * 0.01), (xc + depth, y_face - s * 0.01), (xc, y_face + s * depth)], z0 - 1, z1 + 1)
    return L.sub(pad, tri)


def run(context):
    des = L.design()
    root = des.rootComponent
    pv = L.params(des)
    M = L.std_materials(des, pv)
    L.clear_prefix(root, PFX)

    zj6, zwc, d6 = pv("z_j6"), pv("z_wc"), pv("d6")
    w = pv("wall")
    gbt, gz, ghx = pv("g_base_t"), pv("g_z"), pv("g_hx")
    pr, pw_ = pv("pinion_r"), pv("pinion_w")
    rw, rh = pv("rack_w"), pv("rack_h")
    ft, fw, flen = pv("finger_t"), pv("finger_w"), pv("finger_len")
    padL, padT, padW = pv("pad_len"), pv("pad_t"), pv("pad_w")
    gg, travel = pv("grip_gap"), pv("grip_hi")
    s_top, s_bot, s_near, s_far, s_hw = pv("srv_top"), pv("srv_bot"), pv("srv_near"), pv("srv_far"), pv("srv_wid") / 2
    mh_y = pv("mh_y")
    z_tcp = zwc + d6

    pz0, pz1 = zj6, zj6 + gbt                     # base plate
    # racks (x ranges) and pinion
    px0, px1 = ghx, ghx + pw_                     # pinion x -6..+6
    rs = pv("rack_span")                          # v2.1: racks no longer follow the (wider) finger plate
    ux0, ux1 = -rs / 2, -rs / 2 + rw              # upper rack x -5.5..-0.5
    lx0, lx1 = rs / 2 - rw, rs / 2                # lower rack x  0.5.. 5.5
    zu0, zu1 = gz + pr, gz + pr + rh              # upper rack z (pitch face at the bottom)
    zl0, zl1 = gz - pr - rh, gz - pr              # lower rack z (pitch face at the top)
    if zl0 < pz1 + 0.3:
        raise RuntimeError("lower rack hits the base plate: raise g_pin_up")
    cov0 = zu1 + 0.5
    cov1 = cov0 + w
    fz0 = cov1 + 0.5                              # finger plates start above the cover
    fz1 = fz0 + flen
    pad_z0, pad_z1 = z_tcp - padL / 2, z_tcp + padL / 2
    if pad_z0 < fz0 + 1 or pad_z1 > fz1:
        raise RuntimeError("pad does not fit on the finger for d6 = %.1f" % d6)
    # rack y spans at slider 0 (closed)
    up_y0, up_y1 = -(travel + 6), gg + ft + 5     # upper rack, carries finger_l at its +Y side
    col_r_y0, col_r_y1 = -(pr + 2 + pv("finger_col")), -(pr + 2)   # finger_r column outside the pinion OD (r+1); M9: 8 mm deep
    lo_y0, lo_y1 = col_r_y0, travel + 6
    box_y0, box_y1 = col_r_y0 - travel - 3, up_y1 + travel + 3
    bx0, bx1 = px0 - 2.0, lx1 + 0.5 + w           # rack-box x extent (-X open: servo horn side)

    # ================= link6 body =================
    base = L.box(bx0, bx1, box_y0, box_y1, pz0, pz1)                            # under the rack box
    L.union(base, L.cylax("z", (0, 0), 20.0, pz0, pz1))
    # servo strip (G frame: L z -> +X, L x -> -Y, L y -> -Z)
    sx_bot = ghx - s_bot                                                          # case bottom face x
    L.union(base, L.box(sx_bot - 3.3, bx0 + 0.01, -s_far - 2, s_near + 2, pz0, pz1))
    # camera strip
    cam_x = pv("cam_off")
    cb = pv("cam_board")
    L.union(base, L.box(bx1 - 0.01, cam_x + cb / 2 + 2, -cb / 2 - 2, cb / 2 + 2, pz0, pz1))
    L.sub(base, L.horn_holes("z", (0, 0), pz0 - 1, pz1 + 1, recess=(pz0 - 1, pz0 + pv("horn_screw_up") + 0.3)))
    # servo mount plate on the case bottom face + saddle under the case
    mp1 = sx_bot - 0.3
    mp0 = mp1 - 3.0
    mount = L.box(mp0, mp1, -s_far - 2, s_near + 2, pz1 - 0.01, gz + s_hw + 2)
    L.sub(mount, L.box(mp0 - 1, mp1 + 1, -29.9 - 0.5, -19.9 + 0.5, gz - 9.7, gz + 9.7))
    L.sub(mount, L.cylax("x", (0, gz), pv("idle_boss_d") / 2 + 0.5, mp0 - 1, mp1 + 1))
    for lxh in (pv("mh_bot_x1"), pv("mh_bot_x2")):
        for lyh in (-mh_y, mh_y):
            L.sub(mount, L.cylax("x", (-lxh, gz - lyh), 1.1, mp0 - 1, mp1 + 1))
    saddle = L.box(sx_bot + 2, ghx - s_top - 2, -s_far + 1, s_near - 1, pz1 - 0.01, gz - s_hw - 0.3)
    # rack box: +X wall, end walls, cover with finger slots
    rbox = L.box(lx1 + 0.5, bx1, box_y0, box_y1, pz1 - 0.01, cov1)
    L.union(rbox, L.box(bx0, bx1, box_y0 - w, box_y0, pz1 - 0.01, cov1))
    L.union(rbox, L.box(bx0, bx1, box_y1, box_y1 + w, pz1 - 0.01, cov1))
    cover = L.box(bx0, bx1, box_y0, box_y1, cov0, cov1)
    L.sub(cover, L.box(ux0 - 0.5, ux1 + 0.5, gg - 0.5, gg + ft + travel + 0.5, cov0 - 1, cov1 + 1))       # finger_l
    L.sub(cover, L.box(lx0 - 0.5, lx1 + 0.5, col_r_y0 - travel - 0.5, -gg + 0.5, cov0 - 1, cov1 + 1))   # finger_r bridge
    L.union(rbox, cover)
    # v2 A3: rack keepers on the open -X side (Phase 2 left both racks free to walk off toward -X)
    #   upper rack: strip hanging from the cover, 0.2 mm off the rack face, bottom 1.5 above the pinion OD
    #   lower rack: rail on the base plate, 0.2 mm off the rack face, top 1.5 below the pinion OD
    od = pr + 1.0                                    # m1 tooth tip radius
    keep_u = L.box(ux0 - 2.0, ux0 - 0.2, box_y0, box_y1, gz + od + 1.5, cov0 + 0.01)
    keep_l = L.box(lx0 - 2.2, lx0 - 0.2, box_y0, box_y1, pz1 - 0.01, gz - od - 1.5)
    L.union(rbox, keep_u, keep_l)
    # camera posts (y = +/-(cb/2+1)), camera rests on them
    cz0 = fz0 - 0.5                                  # board underside
    if pv("v2_stage") >= 2:
        # v2.2 camera housing: closed rounded box (r 3) with 2.0 walls on the base-plate strip, open top closed
        # by the board itself (2.5 mm ledge under the board edge), floor pocketed to 2.0, one cross rib with a
        # lightening window (+X half, clear of the board's connector), 12 x 8 USB slot in the -X wall at the floor
        hw_ = 2.0
        hx0, hx1 = cam_x - cb / 2 - hw_, cam_x + cb / 2 + hw_          # 17 .. 53
        hy = cb / 2 + hw_                                              # +/-18
        zf = pz1 - 1.0                                                 # floor top (2.0 floor)
        posts = L.rrect("z", cam_x, 0, hx1 - hx0, 2 * hy, 3.0, pz1 - 0.01, cz0)
        L.sub(posts, L.rrect("z", cam_x, 0, cb, cb, 1.0, zf, cz0 + 1))
        L.union(posts, L.rrect_tube("z", cam_x, 0, cb + 0.02, cb + 0.02, 1.0, 2.5, cz0 - 2.0, cz0))      # board ledge
        rib = L.box(cam_x + 9.0, cam_x + 11.0, -cb / 2 - 0.01, cb / 2 + 0.01, zf - 0.01, cz0 - 2.0 + 0.01)
        L.sub(rib, L.box(cam_x + 8, cam_x + 12, -12.0, 12.0, zf + 4.0, cz0 - 6.0))
        L.union(posts, rib)
        L.sub(posts, L.box(hx0 - 1, hx0 + hw_ + 1, -6.0, 6.0, pz1, pz1 + 8.0))                        # USB slot 12 x 8 on the plate
        L.sub(base, L.rrect("z", cam_x, 0, cb, cb, 1.0, zf, pz1 + 1))                                  # floor pocket
    else:
        posts = L.box(cam_x - cb / 2 - 2, cam_x + cb / 2 + 2, cb / 2, cb / 2 + 2, pz1 - 0.01, cz0)
        L.union(posts, L.box(cam_x - cb / 2 - 2, cam_x + cb / 2 + 2, -cb / 2 - 2, -cb / 2, pz1 - 0.01, cz0))
    body = L.union(base, mount, saddle, rbox, posts)
    S2 = pv("v2_stage") >= 2
    ctv = pv("cover_t")
    g_items = []
    if S2:
        # v2 B: servo cover (1.6 top + side walls over the gripper STS3215), stops 1.5 mm short of the horn
        hx_end = ghx - pv("horn_t") - pv("horn_hub_t") - 1.5          # x -10
        cy0, cy1 = -s_far - 2, s_near + 2
        ztop = gz + s_hw + 2
        cov = L.box(mp0, hx_end, cy0, cy1, ztop, ztop + ctv)
        L.union(cov, L.box(mp0, hx_end, cy0, cy0 + ctv, pz1 - 0.01, ztop + 0.01))
        L.union(cov, L.box(mp0, hx_end, cy1 - ctv, cy1, pz1 - 0.01, ztop + 0.01))
        L.union(body, cov)
    pinion = L.cylax("x", (0, gz), pr, px0, px1)
    L.sub(pinion, L.horn_holes("x", (0, gz), px0 - 1, px0 + 4))
    cam = L.box(cam_x - cb / 2, cam_x + cb / 2, -cb / 2, cb / 2, cz0, cz0 + 1.6)
    L.union(cam, L.box(cam_x - 7, cam_x + 7, -7, 7, cz0 + 1.6, cz0 + 9.6))
    cam_vol = cam.volume
    if S2:
        # camera hood: rounded square tube around the 14 x 14 lens block, 1 mm above the lens top
        # (80 deg diagonal FOV cone from a Ø8 aperture reaches the wall only 3.8 mm above the lens)
        g_items.append(("camera_hood", L.rrect_tube("z", cam_x, 0, 17.6, 17.6, 2.0, ctv, cz0 + 1.6, cz0 + 9.6 + 1.0), M["petg"]))

    o6 = L.occ_of(root, "link6")
    mcam = L.mass_material(des, "camera_arm6", pv("cam_mass"), cam_vol)
    L.add_bodies(o6.component, PFX + "link6", [
        ("gripper_body", body, M["petg"]),
        ("pinion_m1_20T", pinion, M["petg"]),
        ("wrist_camera", cam, mcam),
    ] + g_items)

    # ================= fingers =================
    # finger_l: upper rack + column + plate + pad (gripping face at y = +gg, plate toward +Y)
    fl = L.box(ux0, ux1, up_y0, up_y1, zu0, zu1)
    L.union(fl, L.box(ux0, ux1, gg, gg + ft, zu1 - 0.01, fz0 + 0.01))
    plate_l = L.box(-fw / 2, fw / 2, gg, gg + ft, fz0, fz1)
    L.sub(plate_l, L.box(-padW / 2, padW / 2, gg - 1, gg + padT, pad_z0, pad_z1))
    L.union(fl, plate_l)
    pad_l = vgroove_pad(-padW / 2, padW / 2, gg, gg + padT, pad_z0, pad_z1, 1.5)
    # finger_r: lower rack + column outside the pinion + bridge over the box + plate + pad (face at y = -gg)
    fr = L.box(lx0, lx1, lo_y0, lo_y1, zl0, zl1)
    L.union(fr, L.box(lx0, lx1, col_r_y0, col_r_y1, zl1 - 0.01, fz0 + 0.01))
    L.union(fr, L.box(lx0, lx1, col_r_y0, -gg, gz + pr + 1.5, fz0 + 0.01))    # bridge over the pinion (OD r+1), through the cover slot; M9: 6.4 mm deep
    plate_r = L.box(-fw / 2, fw / 2, -gg - ft, -gg, fz0, fz1)
    L.sub(plate_r, L.box(-padW / 2, padW / 2, -gg - padT, -gg + 1, pad_z0, pad_z1))
    L.union(fr, plate_r)
    pad_r = vgroove_pad(-padW / 2, padW / 2, -gg, -gg - padT, pad_z0, pad_z1, 1.5)

    ol = L.occ_of(root, "finger_l")
    orr = L.occ_of(root, "finger_r")
    L.add_bodies(ol.component, PFX + "finger_l", [("finger_l", fl, M["petg"]), ("pad_l", pad_l, M["tpu"])])
    L.add_bodies(orr.component, PFX + "finger_r", [("finger_r", fr, M["petg"]), ("pad_r", pad_r, M["tpu"])])

    # ================= checks =================
    rep = {"z": {"rack_up": [zu0, zu1], "rack_lo": [zl0, zl1], "cover": [cov0, cov1], "finger": [fz0, fz1],
                 "pad": [pad_z0, pad_z1], "tcp": z_tcp, "d6": d6}}
    rep["interference_closed"] = L.interference(des, root)
    # TCP = midpoint of the two pad face centres
    pl = ol.component.bRepBodies.itemByName("pad_l").boundingBox
    prr = orr.component.bRepBodies.itemByName("pad_r").boundingBox
    cl = [(pl.minPoint.x + pl.maxPoint.x) * 5, pl.minPoint.y * 10, (pl.minPoint.z + pl.maxPoint.z) * 5]
    cr = [(prr.minPoint.x + prr.maxPoint.x) * 5, prr.maxPoint.y * 10, (prr.minPoint.z + prr.maxPoint.z) * 5]
    tcp = [(cl[i] + cr[i]) / 2 for i in range(3)]
    tp = root.constructionPoints.itemByName("P_tcp").geometry
    rep["tcp_from_pads"] = [round(v, 3) for v in tcp]
    rep["P_tcp"] = [round(tp.x * 10, 3), round(tp.y * 10, 3), round(tp.z * 10, 3)]
    rep["tcp_off_J6_axis_mm"] = round(math.hypot(tcp[0], tcp[1]), 4)
    rep["link_mass"] = L.link_mass(root)
    rep["link6_bodies_g"] = L.body_masses(o6.component)
    print(json.dumps(rep))
