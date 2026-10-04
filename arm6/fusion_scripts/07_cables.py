"""07_cables.py - arm6 M7: cable passages.

Rerunnable: deletes its own features (prefix "M7_") and re-cuts. Run AFTER 03..06. If any of those is
rerun, rerun this script too (its Combine cuts target their bodies).
Cuts:
- connector windows (10 x 18 mm, L x 9..19, L y +/-9 in each servo frame) through the printed part
  under the case bottom of J1, J2, J4, J5, J6 and G. Each plug then has free space behind it.
  J3 is not cut: since v2 A2 its case bottom is open, with a 12x8x10 plug keep-out >= 3 mm clear of link3.
- Ø cable_d holes in the upper-arm tube: +X wall near the shoulder, -Y wall below the cradle.
The full route is documented in the progress log (M7).
"""
import sys, os, importlib, json, math
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)
import adsk.core, adsk.fusion

PFX = "M7_"
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
NX, NY, NZ = (-1, 0, 0), (0, -1, 0), (0, 0, -1)


ONLY = globals().get("ONLY", None)   # v2.2: e.g. ["link6"] re-cuts only those connector windows (keeps other M7/M9 features)


def run(context):
    des = L.design()
    root = des.rootComponent
    pv = L.params(des)
    if ONLY:
        for ln in ONLY:
            L.clear_prefix(root, PFX + "conn_" + ln)
    else:
        L.clear_prefix(root, PFX)
    sb = pv("srv_bot")
    cd = pv("cable_d")
    servos = [  # (link, target body, frame images, origin)
        ("base_link", "base_shell", (NX, NY, Z), (0, 0, pv("z_j1"))),
        ("link1", "turret", (X, NZ, Y), (pv("m2_x"), pv("m2_hy"), pv("m2_z"))),
        ("link3", "elbow_bracket", (NX, NY, Z), (0, 0, pv("z_j4"))),
        ("link4", "forearm", (NZ, NX, Y), (0, pv("j5_hy"), pv("z_wc"))),
        ("link5", "wrist_bracket", (NX, NY, Z), (0, 0, pv("z_j6"))),
        ("link6", "gripper_body", (NY, NZ, X), (pv("g_hx"), 0, pv("g_z"))),
    ]
    done = []
    for link, target, fr, org in servos:
        if ONLY and link not in ONLY:
            continue
        win = L.box(9.0, 19.0, -9.0, 9.0, -(sb + 9.0), -(sb - 1.0))
        L.TBM.transform(win, L.frame_matrix(fr[0], fr[1], fr[2], org))
        comp = L.occ_of(root, link).component
        L.cut_bodies(comp, PFX + "conn_" + link, target, [win])
        done.append(link)
    # upper-arm cable holes
    if ONLY and "link2" not in ONLY:
        fixed = L.fix_materials(des, root, L.std_materials(des, pv))
        print(json.dumps({"connector_windows": done, "materials_fixed": fixed, "interference": L.interference(des, root),
                          "link_mass": L.link_mass(root)}))
        return
    zj2 = pv("z_j2")
    z_floor0 = pv("z_j3") - pv("srv_far") - 0.3 - pv("wall")
    uax = pv("ua2_x") if pv("v2_stage") >= 2 else pv("ua_x")
    h1 = L.cylax("x", (0, zj2 + 25.0), cd / 2, uax / 2 - 5, uax / 2 + 5)
    h2 = L.cylax("y", (0, z_floor0 - 12.0), cd / 2, -pv("ua_y") / 2 - 5, -pv("ua_y") / 2 + 5)
    L.cut_bodies(L.occ_of(root, "link2").component, PFX + "holes_link2", "upper_arm", [h1, h2])
    fixed = L.fix_materials(des, root, L.std_materials(des, pv))
    rep = {"connector_windows": done, "materials_fixed": fixed, "interference": L.interference(des, root), "link_mass": L.link_mass(root)}
    print(json.dumps(rep))
