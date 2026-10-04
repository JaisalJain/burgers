"""11_export_urdf.py - arm6 M11: own URDF exporter (no add-in).

At the zero pose every link frame is axis-aligned with the world and sits on its joint point, so:
- each link's bodies go to one STL in WORLD coordinates (meshes/<link>.stl), and the URDF offsets
  the mesh by minus the link frame's world position (scale declared from a measured STL bbox);
- mass, CoM and inertia come from Fusion physical properties. getXYZMomentsOfInertia() returns the
  inertia tensor about the WORLD ORIGIN in kg*cm^2, order (xx, yy, zz, xy, yz, xz), off-diagonals in
  tensor convention (I_xy = -sum m x y). This was verified on a 100 mm test cube at (100, 50, 30) mm.
  It is shifted to the CoM with the parallel-axis theorem: I_C = I_O - m (|c|^2 E - c c^T).
- joint origins are read from the as-built joints' geometry (world), so they are as-built, not copied.
Names, structure, efforts and velocities follow arm6_ref.urdf, plus prismatic finger_l / finger_r
(finger_r mimics finger_l) and a fixed tcp frame. Limits are the as-built Fusion joint limits.
Output: <OUT>/urdf/arm6.urdf, <OUT>/meshes/*.stl, <OUT>/urdf/arm6_inertials.json

v2: visual meshes are split by colour role (arm6lib.role_of): meshes/<link>_shell|_joint|_accent.stl, each
its own <visual> with a material rgba from the col_* parameters (medium refinement); one collision mesh
meshes/<link>_col.stl with every body of the link (low refinement; MuJoCo uses its convex hull).
Before exporting, the previous export is copied once to <OUT>_phase2 (BACKUP global, default True; skipped
if that folder exists). The MJCF (visual group 2 contype 0, collision group 3, excludes) is built from
this URDF by claude/phase2_verify/m12_verify.py.
"""
import sys, os, importlib, json, math, struct, shutil
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
OUT = os.path.expanduser(r"~\Documents\arm6\description")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)
import adsk.core, adsk.fusion

BACKUP = globals().get("BACKUP", True)
ROLES = ("shell", "joint", "accent")
ROBOT_NAME = "burgers"      # v2.1 display name; files, folders, components and scripts stay "arm6"
LINKS = ["base_link", "link1", "link2", "link3", "link4", "link5", "link6", "finger_l", "finger_r"]
# joint name, parent, child, type, axis (URDF, in parent frame = world axes at zero), effort, velocity
JOINTS = [
    ("j1", "base_link", "link1", "revolute", (0, 0, 1), 2.94, 2.0),
    ("j2", "link1", "link2", "revolute", (0, 1, 0), 8.82, 2.0),
    ("j3", "link2", "link3", "revolute", (0, 1, 0), 4.90, 2.0),
    ("j4", "link3", "link4", "revolute", (0, 0, 1), 2.94, 3.0),
    ("j5", "link4", "link5", "revolute", (0, 1, 0), 2.94, 3.0),
    ("j6", "link5", "link6", "revolute", (0, 0, 1), 2.94, 3.0),
    ("finger_l", "link6", "finger_l", "prismatic", (0, 1, 0), 147.0, 0.047),
    ("finger_r", "link6", "finger_r", "prismatic", (0, -1, 0), 147.0, 0.047),
]


def stl_bbox(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:5] == b"solid" and b"facet" in data[:400]:
        xs = [list(map(float, l.split()[1:4])) for l in data.decode(errors="ignore").splitlines()
              if l.strip().startswith("vertex")]
    else:
        n = struct.unpack("<I", data[80:84])[0]
        xs = []
        for i in range(n):
            off = 84 + i * 50 + 12
            v = struct.unpack("<9f", data[off:off + 36])
            xs += [v[0:3], v[3:6], v[6:9]]
    mn = [min(p[k] for p in xs) for k in range(3)]
    mx = [max(p[k] for p in xs) for k in range(3)]
    return mn, mx, len(xs) // 3


def write_stl(em, bodies, path, refine):
    """Export bodies (assembly proxies, world coords) one by one and merge into one binary STL."""
    tris, ntri = b"", 0
    for i, bp in enumerate(bodies):
        tmp = path[:-4] + "_tmp%d.stl" % i
        opt = em.createSTLExportOptions(bp, tmp)
        opt.meshRefinement = refine
        opt.isBinaryFormat = True
        em.execute(opt)
        with open(tmp, "rb") as fh:
            data = fh.read()
        n = struct.unpack("<I", data[80:84])[0]
        tris += data[84:84 + 50 * n]
        ntri += n
        os.remove(tmp)
    with open(path, "wb") as fh:
        fh.write(("arm6 " + os.path.basename(path)).encode().ljust(80, b" "))
        fh.write(struct.pack("<I", ntri))
        fh.write(tris)
    return ntri


def run(context):
    if BACKUP and os.path.isdir(os.path.join(OUT, "urdf")) and not os.path.isdir(OUT + "_phase2"):
        shutil.copytree(OUT, OUT + "_phase2", ignore=shutil.ignore_patterns("selfcollision_map.json", "_scm_parts"))
    des = L.design()
    root = des.rootComponent
    occ = {o.component.name: o for o in root.occurrences}
    fixed = L.fix_materials(des, root, L.std_materials(des, L.params(des)))   # recomputes can reset materials
    J = {j.name: j for j in root.asBuiltJoints}
    for j in J.values():  # export at the zero pose
        jm = j.jointMotion
        if jm.jointType == adsk.fusion.JointTypes.SliderJointType:
            jm.slideValue = 0
        else:
            jm.rotationValue = 0
    os.makedirs(os.path.join(OUT, "urdf"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "meshes"), exist_ok=True)

    # ---- link frames (world, m) from the as-built joint origins ----
    frame = {"base_link": (0.0, 0.0, 0.0)}
    jinfo = {}
    for name, par, ch, typ, ax, eff, vel in JOINTS:
        g = J[name].geometry.origin
        frame[ch] = (g.x / 100.0, g.y / 100.0, g.z / 100.0)
        jm = J[name].jointMotion
        if typ == "revolute":
            lim = jm.rotationLimits
            lo, hi = lim.minimumValue, lim.maximumValue
        else:
            lim = jm.slideLimits
            lo, hi = lim.minimumValue / 100.0, lim.maximumValue / 100.0
        jinfo[name] = (lo, hi)

    # ---- inertials + meshes ----
    em = des.exportManager
    inert, meshes = {}, {}
    for ln in LINKS:
        comp = occ[ln].component
        pp = comp.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy)
        m = pp.mass
        c = pp.centerOfMass
        cw = [c.x / 100.0, c.y / 100.0, c.z / 100.0]                       # m, world
        _, xx, yy, zz, xy, yz, xz = pp.getXYZMomentsOfInertia()              # kg cm^2 about world origin
        IO = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
        cc = [c.x, c.y, c.z]                                                  # cm
        c2 = sum(v * v for v in cc)
        IC = [[(IO[i][k] - m * ((c2 if i == k else 0.0) - cc[i] * cc[k])) * 1e-4 for k in range(3)] for i in range(3)]
        f = frame[ln]
        inert[ln] = {"mass": m, "com_world": cw, "com_link": [cw[i] - f[i] for i in range(3)], "I_com": IC,
                     "frame_world": list(f), "bodies": [b.name for b in comp.bRepBodies]}
        # v2: visual meshes split by colour role + one collision mesh with all bodies
        meshes[ln] = {}
        for role in ROLES:
            bl = [b.createForAssemblyContext(occ[ln]) for b in comp.bRepBodies if L.role_of(b.name) == role]
            if not bl:
                continue
            path = os.path.join(OUT, "meshes", "%s_%s.stl" % (ln, role))
            write_stl(em, bl, path, adsk.fusion.MeshRefinementSettings.MeshRefinementMedium)
            mn, mx, nt = stl_bbox(path)
            meshes[ln][role] = {"bbox": [mn, mx], "tris": nt, "bytes": os.path.getsize(path),
                                "bodies": [b.name for b in comp.bRepBodies if L.role_of(b.name) == role]}
        path = os.path.join(OUT, "meshes", "%s_col.stl" % ln)
        write_stl(em, [b.createForAssemblyContext(occ[ln]) for b in comp.bRepBodies], path,
                  adsk.fusion.MeshRefinementSettings.MeshRefinementLow)
        mn, mx, nt = stl_bbox(path)
        meshes[ln]["col"] = {"bbox": [mn, mx], "tris": nt, "bytes": os.path.getsize(path)}
    # Phase 2 single meshes (<link>.stl) are superseded
    for ln in LINKS:
        p = os.path.join(OUT, "meshes", ln + ".stl")
        if os.path.exists(p):
            os.remove(p)

    # ---- scale from a known body: base_link spans z 0 .. 67 mm (6810 tower top) ----
    zspan = meshes["base_link"]["col"]["bbox"][1][2] - meshes["base_link"]["col"]["bbox"][0][2]
    unit = {67.0: 0.001, 6.7: 0.01, 0.067: 1.0}   # base spans z 0 .. 67 (bearing tower top); mm / cm / m -> metres
    scale = min(unit.items(), key=lambda kv: abs(kv[0] - zspan) / kv[0])[1]

    # ---- URDF ----
    pv = L.params(des)
    o = ['<?xml version="1.0"?>', '<!-- arm6 as-built, exported from Fusion (arm6) by 11_export_urdf.py. Zero pose = candle.',
         '     Meshes are in world coordinates at the zero pose (scale %g); each visual/collision origin is minus the link frame. -->' % scale,
         '<robot name="%s">' % ROBOT_NAME] + ['  <material name="arm6_%s"><color rgba="%.4f %.4f %.4f 1"/></material>'
                                  % (r, pv("col_%s_r" % r) / 255.0, pv("col_%s_g" % r) / 255.0, pv("col_%s_b" % r) / 255.0) for r in ROLES] + [
         '  <link name="world"/>',
         '  <joint name="world_fixed" type="fixed"><parent link="world"/><child link="base_link"/><origin xyz="0 0 0"/></joint>']
    for ln in LINKS:
        d = inert[ln]
        I = d["I_com"]
        f = d["frame_world"]
        mo = "%.6f %.6f %.6f" % (-f[0], -f[1], -f[2])
        def mesh(fn):
            return '<geometry><mesh filename="../meshes/%s.stl" scale="%g %g %g"/></geometry>' % (fn, scale, scale, scale)
        o.append('  <link name="%s">' % ln)
        o.append('    <inertial><origin xyz="%.6f %.6f %.6f"/><mass value="%.5f"/>'
                 '<inertia ixx="%.4e" iyy="%.4e" izz="%.4e" ixy="%.4e" ixz="%.4e" iyz="%.4e"/></inertial>'
                 % (d["com_link"][0], d["com_link"][1], d["com_link"][2], d["mass"],
                    I[0][0], I[1][1], I[2][2], I[0][1], I[0][2], I[1][2]))
        for role in ROLES:
            if role in meshes[ln]:
                o.append('    <visual name="%s_%s"><origin xyz="%s"/>%s<material name="arm6_%s"/></visual>'
                         % (ln, role, mo, mesh("%s_%s" % (ln, role)), role))
        o.append('    <collision name="%s_col"><origin xyz="%s"/>%s</collision>' % (ln, mo, mesh(ln + "_col")))
        o.append('  </link>')
    for name, par, ch, typ, ax, eff, vel in JOINTS:
        fp, fc = frame[par], frame[ch]
        xyz = "%.6f %.6f %.6f" % tuple(fc[i] - fp[i] for i in range(3))
        lo, hi = jinfo[name]
        mimic = '<mimic joint="finger_l" multiplier="1" offset="0"/>' if name == "finger_r" else ""
        o.append('  <joint name="%s" type="%s"><parent link="%s"/><child link="%s"/><origin xyz="%s"/>'
                 '<axis xyz="%d %d %d"/><limit lower="%.4f" upper="%.4f" effort="%.2f" velocity="%.3f"/>%s</joint>'
                 % (name, typ, par, ch, xyz, ax[0], ax[1], ax[2], lo, hi, eff, vel, mimic))
    tcp = root.constructionPoints.itemByName("P_tcp").geometry
    f6 = frame["link6"]
    o.append('  <link name="tcp"/>')
    o.append('  <joint name="tcp_fixed" type="fixed"><parent link="link6"/><child link="tcp"/><origin xyz="%.6f %.6f %.6f"/></joint>'
             % (tcp.x / 100 - f6[0], tcp.y / 100 - f6[1], tcp.z / 100 - f6[2]))
    # v2.2: fixed camera frame at the lens optical centre (taken as the centre of the lens block's top face,
    # i.e. the aperture), Z along the optical axis (+Z), X toward +X: identity rotation in link6
    cb = occ["link6"].component.bRepBodies.itemByName("wrist_camera").boundingBox
    cam_w = ((cb.minPoint.x + cb.maxPoint.x) / 200.0, (cb.minPoint.y + cb.maxPoint.y) / 200.0, cb.maxPoint.z / 100.0)
    cam_l = [cam_w[i] - f6[i] for i in range(3)]
    o.append('  <link name="wrist_cam"/>')
    o.append('  <joint name="wrist_cam_fixed" type="fixed"><parent link="link6"/><child link="wrist_cam"/>'
             '<origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/></joint>' % tuple(cam_l))
    o.append('</robot>')
    urdf = "\n".join(o) + "\n"
    with open(os.path.join(OUT, "urdf", "arm6.urdf"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(urdf)
    with open(os.path.join(OUT, "urdf", "arm6_inertials.json"), "w", encoding="utf-8") as fh:
        json.dump({"wrist_cam": {"parent": "link6", "xyz_link_m": cam_l, "xyz_world_m": list(cam_w), "rpy": [0, 0, 0]},
                   "inertials": inert, "meshes": meshes, "scale": scale, "frames": frame,
                   "limits": {k: list(v) for k, v in jinfo.items()}}, fh, indent=1)
    print(json.dumps({"wrist_cam_link_mm": [round(v * 1000, 3) for v in cam_l], "materials_fixed": fixed, "scale": scale, "base_zspan_raw": zspan,
                      "meshes": {k: {r: [v[r]["tris"], v[r]["bytes"]] for r in v} for k, v in meshes.items()},
                      "urdf_bytes": len(urdf)}))
