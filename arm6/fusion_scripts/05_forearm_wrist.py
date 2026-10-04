"""05_forearm_wrist.py - arm6 M5: link4 (forearm) + link5 (wrist), the spherical wrist.

Rerunnable: deletes its own Base Features (prefix "M5_") and rebuilds from user parameters.
link4: plate bolted to the J4 horn (4x M3, Ø14 PCD, screw-head recess), 32 x 26 x 2.0 tube,
  yoke (top yoke_drop below the wrist centre, under the link5 sweep), J5 STS3215 cradle on -Y
  (side walls, floor under the far end, outer plate with 4x M2 into the case bottom, bump and
  idle-boss cut-outs), +Y arm with a 684 bearing on the J5 axis.
link5: two 3 mm side walls (-Y bolted to the J5 horn) + floor carrying the J6 STS3215 (4x M2),
  Ø4 steel pin on +Y running in the 684.
Checks: J4/J5/J6 axis intersection measured from the horn cylinders. Joint sweeps: 08b_sweep.py.
"""
import sys, os, importlib, json, math
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)
import adsk.core, adsk.fusion

PFX = "M5_"


def rot(axis, deg, p):
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(deg), adsk.core.Vector3D.create(*axis), adsk.core.Point3D.create(p[0] / 10, p[1] / 10, p[2] / 10))
    return m


def horn_axis(comp, name):
    """Axis (origin mm, unit dir) of the Ø20 horn disc cylinder of body `name` in comp."""
    b = comp.bRepBodies.itemByName(name)
    for f in b.faces:
        g = f.geometry
        if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and abs(g.radius - 1.0) < 1e-6:
            o, a = g.origin, g.axis
            a.normalize()
            return [o.x * 10, o.y * 10, o.z * 10], [a.x, a.y, a.z]
    raise RuntimeError("horn cylinder not found in " + name)


def line_dist(p1, d1, p2, d2):
    """Closest distance between two infinite lines and the midpoint of the closest points."""
    sub = lambda a, b: [a[i] - b[i] for i in range(3)]
    dot = lambda a, b: sum(a[i] * b[i] for i in range(3))
    cross = lambda a, b: [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    n = cross(d1, d2)
    w0 = sub(p1, p2)
    if math.sqrt(dot(n, n)) < 1e-9:
        c = cross(w0, d1)
        return math.sqrt(dot(c, c)), None
    a, b, c, d, e = dot(d1, d1), dot(d1, d2), dot(d2, d2), dot(d1, w0), dot(d2, w0)
    den = a * c - b * b
    s, t = (b * e - c * d) / den, (a * e - b * d) / den
    q1 = [p1[i] + s * d1[i] for i in range(3)]
    q2 = [p2[i] + t * d2[i] for i in range(3)]
    return math.dist(q1, q2), [(q1[i] + q2[i]) / 2 for i in range(3)]


def run(context):
    des = L.design()
    root = des.rootComponent
    pv = L.params(des)
    M = L.std_materials(des, pv)
    L.clear_prefix(root, PFX)

    zj4, zwc, zj6 = pv("z_j4"), pv("z_wc"), pv("z_j6")
    w, bw = pv("wall"), pv("boss_wall")
    fx, fy, ft = pv("fa_x") / 2, pv("fa_y") / 2, pv("fa_t")
    s_top, s_bot, s_near, s_far, s_hw = pv("srv_top"), pv("srv_bot"), pv("srv_near"), pv("srv_far"), pv("srv_wid") / 2
    l5h = pv("l5_half")
    j5hy = pv("j5_hy")
    b5i, b5o, b5w = pv("b5_id") / 2, pv("b5_od") / 2, pv("b5_w")
    mh_y = pv("mh_y")
    g = 0.3

    S2 = pv("v2_stage") >= 2
    ctv = pv("cover_t")
    l4_items, l5_items = [], []
    # ===================== link4 =====================
    pz0, pz1 = zj4, zj4 + 3.0
    yk1 = zwc - pv("yoke_drop")
    yk0 = yk1 - 3.0
    if S2:
        # v2 B: round plate r 20.4 + graphite J4 collar ring (r 20.4..22, 6 mm), rounded fa2 tube 33 x 27 r 4 t 2.0
        plate = L.cylax("z", (0, 0), 20.4, pz0, pz1)
        fx, fy, ft = pv("fa2_x") / 2, pv("fa2_y") / 2, pv("fa2_t")
        tube = L.rrect_tube("z", 0, 0, 2 * fx, 2 * fy, pv("fa2_r"), ft, pz1 - 0.01, yk0 + 0.01)
        l4_items.append(("j4_collar", L.tubeax("z", (0, 0), 22.0, 20.4, pz0, pz1 + 3.0), M["petg"]))
    else:
        plate = L.box(-fx, fx, -fy, fy, pz0, pz1)
        L.union(plate, L.cylax("z", (0, 0), 14.0, pz0, pz1))
        tube = L.shell_box(-fx, fx, -fy, fy, pz1 - 0.01, yk0 + 0.01, ft, ("z-", "z+"))
    L.sub(plate, L.horn_holes("z", (0, 0), pz0 - 1, pz1 + 1, recess=(pz0 - 1, pz0 + pv("horn_screw_up") + 0.3)))
    # J5 case (J5 frame: L x -> -Z, L y -> -X, L z -> +Y; horn face at y = j5hy)
    cy_top = j5hy - s_top                    # case top plate (toward link5)
    cy_bot = j5hy - s_bot                    # case bottom plate
    cz_far = zwc - s_far
    cz_near = zwc + s_near
    wx0, wx1 = s_hw + g, s_hw + g + w
    oy1 = cy_bot - g
    oy0 = oy1 - w
    arm_y0, arm_y1 = l5h + 0.5, l5h + 0.5 + b5w
    yoke = L.box(-fx, fx, oy0, arm_y1, yk0, yk1)
    if S2:
        # J5 side pod (same style as the J2 pod): rounded box (r 4 in XZ) with a 1.6 top wall above the
        # case near end; the case side stays open toward link5
        ztop = cz_near + 2.0 + ctv
        cradle = L.rrect("y", 0, (yk1 + ztop) / 2, 2 * wx1, ztop - yk1 + 0.01, 4.0, oy0, cy_top)
        L.sub(cradle, L.box(-wx0, wx0, oy1, cy_top + 1, yk1 - 1, cz_far - g - w))
        L.sub(cradle, L.box(-wx0, wx0, oy1, cy_top + 1, cz_far - g, ztop - ctv))
    else:
        cradle = L.box(-wx1, wx1, oy0, oy1, yk1 - 0.01, cz_near + 2.0)              # outer plate
        for sgn in (1, -1):
            L.union(cradle, L.box(sgn * wx0, sgn * wx1, oy0, cy_top, yk1 - 0.01, cz_near))
        L.union(cradle, L.box(-wx1, wx1, oy0, cy_top, cz_far - g - w, cz_far - g))  # floor under the far end
    # outer plate cut-outs: bump, idle boss, M2 holes
    L.sub(cradle, L.box(-9.7, 9.7, oy0 - 1, oy1 + 1, zwc - 29.9 - 0.5, zwc - 19.9 + 0.5))
    L.sub(cradle, L.cylax("y", (0, zwc), pv("idle_boss_d") / 2 + 0.5, oy0 - 1, oy1 + 1))
    for lx in (pv("mh_bot_x1"), pv("mh_bot_x2")):
        for ly in (-mh_y, mh_y):
            L.sub(cradle, L.cylax("y", (-ly, zwc - lx), 1.1, oy0 - 1, oy1 + 1))
    # +Y arm with the 684 seat
    arm = L.box(-8.0, 8.0, arm_y0, arm_y1, yk1 - 0.01, zwc)
    L.union(arm, L.cylax("y", (0, zwc), b5o + bw, arm_y0, arm_y1))
    L.sub(arm, L.cylax("y", (0, zwc), b5o, arm_y0 - 1, arm_y1 + 1))
    fore = L.union(plate, tube, yoke, cradle, arm)
    b684 = L.tubeax("y", (0, zwc), b5o, b5i + 0.25, arm_y0, arm_y1)
    if S2:
        # J5 round hub look: graphite Ø42 caps on the +Y arm (bearing visible through r b5o) and on the pod face
        r5 = pv("hub_r5")
        l4_items.append(("j5_cap_pY", L.tubeax("y", (0, zwc), r5, b5o, arm_y1, arm_y1 + ctv), M["petg"]))
        l4_items.append(("j5_cap_nY", L.cylax("y", (0, zwc), r5, oy0 - ctv, oy0), M["petg"]))
    o4 = L.occ_of(root, "link4")
    L.add_bodies(o4.component, PFX + "link4", [("forearm", fore, M["petg"]), ("b684", b684, M["steel"])] + l4_items)

    # ===================== link5 =====================
    cz_bot = zj6 - s_bot                     # J6 case bottom plate
    f1 = cz_bot - g
    f0 = f1 - w
    ex0, ex1 = -s_far - g - w, s_near + g + w
    wt = l5h - (s_hw + 0.5)                  # wall thickness (3.0)
    wz1 = zj6 - 5.0
    wrist = L.box(ex0, ex1, -l5h, l5h, f0, f1)                                   # floor
    L.sub(wrist, L.box(-29.9 - 0.5, -19.9 + 0.5, -9.7, 9.7, f0 - 1, f1 + 1))
    L.sub(wrist, L.cylax("z", (0, 0), pv("idle_boss_d") / 2 + 0.5, f0 - 1, f1 + 1))
    for lx in (pv("mh_bot_x1"), pv("mh_bot_x2")):
        for ly in (-mh_y, mh_y):
            L.sub(wrist, L.cylax("z", (-lx, -ly), 1.1, f0 - 1, f1 + 1))
    for sgn in (1, -1):
        y0, y1 = sorted((sgn * (s_hw + 0.5), sgn * l5h))
        if S2:   # rounded side walls (r 4 in XZ)
            wall_b = L.rrect("y", (ex0 + ex1) / 2, (f0 + wz1) / 2, ex1 - ex0, wz1 - f0, 4.0, y0, y1)
        else:
            wall_b = L.box(ex0, ex1, y0, y1, f0, wz1)
        L.union(wall_b, L.cylax("y", (0, zwc), 13.0, y0, y1))
        L.union(wall_b, L.box(-13.0, 13.0, y0, y1, zwc, f0 + 0.01))
        L.union(wrist, wall_b)
    if S2:
        # 1.6 end walls closing the J6 bay at +/-X, cable slot (10 x 8) in the -X wall above the floor
        for xa, xb in ((ex0, ex0 + ctv), (ex1 - ctv, ex1)):
            endw = L.box(xa, xb, -(s_hw + 0.5) - 0.01, s_hw + 0.5 + 0.01, f1 - 0.01, wz1)
            L.inter(endw, L.rrect("y", (ex0 + ex1) / 2, (f0 + wz1) / 2, ex1 - ex0, wz1 - f0, 4.0, -l5h, l5h))
            L.union(wrist, endw)
        L.sub(wrist, L.box(ex0 - 1, ex0 + ctv + 1, -5.0, 5.0, f1 + 1.0, f1 + 9.0))
    L.sub(wrist, L.horn_holes("y", (0, zwc), -l5h - 1, -s_hw, recess=(-l5h - 1, -l5h + pv("horn_screw_up") + 0.3)))
    pin = L.cylax("y", (0, zwc), b5i, s_hw + 0.5, arm_y1)
    L.sub(wrist, L.cylax("y", (0, zwc), b5i, s_hw, l5h + 1))
    o5 = L.occ_of(root, "link5")
    L.add_bodies(o5.component, PFX + "link5", [("wrist_bracket", wrist, M["petg"]), ("pin_J5", pin, M["steel"])])

    # ===================== checks =====================
    rep = {"interference_zero_pose": L.interference(des, root)}
    a4 = horn_axis(o4.component, "horn_J4")
    a5 = horn_axis(o5.component, "horn_J5")
    a6 = horn_axis(L.occ_of(root, "link6").component, "horn_J6")
    d45, m45 = line_dist(*a4, *a5)
    d56, m56 = line_dist(*a5, *a6)
    d46, _ = line_dist(*a4, *a6)
    wc = (0.0, 0.0, zwc)
    rep["wrist"] = {"J4": a4, "J5": a5, "J6": a6, "d45_mm": round(d45, 4), "d56_mm": round(d56, 4),
                    "d46_mm(parallel at zero)": round(d46, 4), "p45": [round(v, 4) for v in m45],
                    "p56": [round(v, 4) for v in m56],
                    "err_to_wc_mm": round(max(math.dist(m45, wc), math.dist(m56, wc)), 4)}
    rep["link_mass"] = L.link_mass(root)
    rep["link4_bodies_g"] = L.body_masses(o4.component)
    rep["link5_bodies_g"] = L.body_masses(o5.component)
    print(json.dumps(rep))
