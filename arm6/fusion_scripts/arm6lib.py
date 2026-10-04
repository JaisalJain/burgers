"""arm6lib.py - shared helpers for the arm6 Fusion build scripts (M3+).

The milestone scripts import this file from the same folder:
    ~\\Documents\\arm6\\fusion_scripts\\arm6lib.py
Geometry is built with the TemporaryBRepManager (exact boxes, cylinders, convex prisms,
booleans) from the CURRENT user-parameter values, then inserted into the link component
inside a named Base Feature. Rerunning a milestone script deletes its own Base Features
(prefix "M<n>_") and rebuilds them, so a parameter change is applied by rerunning the
script. M1/M2 features (sketches, servo envelopes) are never touched.
All lengths in this module are mm (converted to Fusion's cm internally).
"""
import adsk.core, adsk.fusion, math, json

app = adsk.core.Application.get()
TBM = adsk.fusion.TemporaryBRepManager.get()
UNION = adsk.fusion.BooleanTypes.UnionBooleanType
DIFF = adsk.fusion.BooleanTypes.DifferenceBooleanType
INTER = adsk.fusion.BooleanTypes.IntersectionBooleanType


def design():
    if app.activeDocument.name.split(" v")[0] != "arm6":
        raise RuntimeError("active document is not arm6: " + app.activeDocument.name)
    return adsk.fusion.Design.cast(app.activeProduct)


def params(des):
    up = des.userParameters

    def pv(n):  # length params -> mm, others raw
        p = up.itemByName(n)
        if p is None:
            raise RuntimeError("missing user parameter " + n)
        return p.value * 10.0 if p.unit == "mm" else p.value
    return pv


def P(x, y, z):
    return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)


def Vec(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


# ---------------- primitives (mm) ----------------
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = min(x0, x1), max(x0, x1)
    y0, y1 = min(y0, y1), max(y0, y1)
    z0, z1 = min(z0, z1), max(z0, z1)
    c = P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    obb = adsk.core.OrientedBoundingBox3D.create(c, Vec(1, 0, 0), Vec(0, 1, 0),
                                                 (x1 - x0) / 10.0, (y1 - y0) / 10.0, (z1 - z0) / 10.0)
    return TBM.createBox(obb)


def obox(center, ldir, wdir, L, W, H):
    """Oriented box: center (mm tuple), length/width directions (unit tuples), sizes mm."""
    obb = adsk.core.OrientedBoundingBox3D.create(P(*center), Vec(*ldir), Vec(*wdir), L / 10.0, W / 10.0, H / 10.0)
    return TBM.createBox(obb)


def cyl(p1, p2, r):
    return TBM.createCylinderOrCone(P(*p1), r / 10.0, P(*p2), r / 10.0)


def cylax(axis, c, r, a0, a1):
    """Cylinder along a world axis ('x','y','z') through point c=(u,v) of the other two coords."""
    if axis == "x":
        return cyl((a0, c[0], c[1]), (a1, c[0], c[1]), r)
    if axis == "y":
        return cyl((c[0], a0, c[1]), (c[0], a1, c[1]), r)
    return cyl((c[0], c[1], a0), (c[0], c[1], a1), r)


def tubeax(axis, c, ro, ri, a0, a1):
    b = cylax(axis, c, ro, a0, a1)
    if ri > 0:
        sub(b, cylax(axis, c, ri, a0 - 1, a1 + 1))
    return b


def _halfspace_cut(body, axis, a0, a1, p, q, inside_pt):
    """Keep the side of line p->q (in the plane normal to axis) containing inside_pt."""
    (u0, v0), (u1, v1) = p, q
    du, dv = u1 - u0, v1 - v0
    L = math.hypot(du, dv)
    nu, nv = -dv / L, du / L  # left normal
    s = (inside_pt[0] - u0) * nu + (inside_pt[1] - v0) * nv
    if s < 0:
        nu, nv = -nu, -nv
    big = 2000.0
    # box on the OUTSIDE of the edge, to subtract
    cu, cv = (u0 + u1) / 2 - nu * big / 2, (v0 + v1) / 2 - nv * big / 2
    ca = (a0 + a1) / 2
    if axis == "y":   # (u,v) = (x,z)
        center, ld, wd = (cu, ca, cv), (du / L, 0, dv / L), (0, 1, 0)
    elif axis == "x":  # (u,v) = (y,z)
        center, ld, wd = (ca, cu, cv), (0, du / L, dv / L), (1, 0, 0)
    else:              # (u,v) = (x,y)
        center, ld, wd = (cu, cv, ca), (du / L, dv / L, 0), (0, 0, 1)
    cutter = obox(center, ld, wd, big * 4, abs(a1 - a0) + 20, big)
    TBM.booleanOperation(body, cutter, DIFF)


def prism(axis, poly, a0, a1):
    """Convex polygon (list of (u,v)) extruded along axis from a0 to a1.
    axis 'y': (u,v)=(x,z); 'x': (u,v)=(y,z); 'z': (u,v)=(x,y)."""
    us = [p[0] for p in poly]
    vs = [p[1] for p in poly]
    if axis == "y":
        b = box(min(us), max(us), a0, a1, min(vs), max(vs))
    elif axis == "x":
        b = box(a0, a1, min(us), max(us), min(vs), max(vs))
    else:
        b = box(min(us), max(us), min(vs), max(vs), a0, a1)
    cen = (sum(us) / len(us), sum(vs) / len(vs))
    n = len(poly)
    for i in range(n):
        _halfspace_cut(b, axis, a0, a1, poly[i], poly[(i + 1) % n], cen)
    return b


def hull2(axis, c1, r1, c2, r2, a0, a1):
    """Stadium / belt-like convex hull of two circles (centres (u,v)), extruded along axis."""
    b = union(cylax(axis, c1, r1, a0, a1), cylax(axis, c2, r2, a0, a1))
    (u1, v1), (u2, v2) = c1, c2
    d = math.hypot(u2 - u1, v2 - v1)
    ex, ey = (u2 - u1) / d, (v2 - v1) / d
    nx, ny = -ey, ex
    s = (r1 - r2) / d
    c = math.sqrt(max(0.0, 1 - s * s))
    pts = []
    for sign in (1, -1):  # external tangent normals
        mx = s * ex + sign * c * nx
        my = s * ey + sign * c * ny
        pts.append((u1 + r1 * mx, v1 + r1 * my, u2 + r2 * mx, v2 + r2 * my))
    poly = [(pts[0][0], pts[0][1]), (pts[0][2], pts[0][3]), (pts[1][2], pts[1][3]), (pts[1][0], pts[1][1])]
    return union(b, prism(axis, poly, a0, a1))


def union(a, *bs):
    for b in bs:
        if b is not None:
            TBM.booleanOperation(a, b, UNION)
    return a


def sub(a, *bs):
    for b in bs:
        if b is not None:
            TBM.booleanOperation(a, b, DIFF)
    return a


def inter(a, b):
    TBM.booleanOperation(a, b, INTER)
    return a


def copy(b):
    return TBM.copy(b)


def shell_box(x0, x1, y0, y1, z0, z1, t, open_faces=()):
    """Hollow box with wall t; open_faces subset of 'x-','x+','y-','y+','z-','z+'."""
    b = box(x0, x1, y0, y1, z0, z1)
    e = 50.0
    ix0 = x0 + t if "x-" not in open_faces else x0 - e
    ix1 = x1 - t if "x+" not in open_faces else x1 + e
    iy0 = y0 + t if "y-" not in open_faces else y0 - e
    iy1 = y1 - t if "y+" not in open_faces else y1 + e
    iz0 = z0 + t if "z-" not in open_faces else z0 - e
    iz1 = z1 - t if "z+" not in open_faces else z1 + e
    return sub(b, box(ix0, ix1, iy0, iy1, iz0, iz1))


def horn_holes(axis, centre, a0, a1, pcd=14.0, d=3.2, rot45=True, recess_d=5.0, recess=None):
    """4x M3 clearance holes on the horn PCD (+ optional centre recess for the 1.5 mm screw head).
    centre = (u,v) of the axis; recess = (b0,b1) axial range of the recess."""
    out = []
    r = pcd / 2.0
    for k in range(4):
        ang = math.radians(45 + 90 * k) if rot45 else math.radians(90 * k)
        cu, cv = centre[0] + r * math.cos(ang), centre[1] + r * math.sin(ang)
        out.append(cylax(axis, (cu, cv), d / 2.0, a0, a1))
    if recess:
        out.append(cylax(axis, centre, recess_d / 2.0, recess[0], recess[1]))
    h = out[0]
    for o in out[1:]:
        union(h, o)
    return h


# ---------------- materials ----------------
def material(des, name, rho_gcc, base="ABS Plastic"):
    m = des.materials.itemByName(name)
    if m is None:
        lib = app.materialLibraries.itemByName("Fusion Material Library")
        src = lib.materials.itemByName(base) or lib.materials.itemByName("ABS Plastic")
        m = des.materials.addByCopy(src, name)
    m.materialProperties.itemById("structural_Density").value = rho_gcc * 1000.0
    return m


def std_materials(des, pv):
    return {
        "petg": material(des, "PETG_arm6", pv("rho_petg")),
        "steel": material(des, "Steel_arm6", pv("rho_steel"), "Steel"),
        "alu": material(des, "Alu_arm6", pv("rho_alu"), "Aluminum"),
        "rubber": material(des, "Rubber_belt_arm6", 1.20),
        "tpu": material(des, "TPU_arm6", 1.21),
    }


def mass_material(des, name, mass_g, body_vol_cm3):
    """Material whose density makes a body of the given volume weigh mass_g."""
    return material(des, name, mass_g / body_vol_cm3)


# ---------------- components / features ----------------
def occ_of(root, name):
    for o in root.occurrences:
        if o.component.name == name:
            return o
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def clear_prefix(root, prefix):
    """Delete features / sketches / construction geometry named with prefix in every component, in
    reverse timeline order (deleting an early fillet would otherwise make later ones fail to recompute)."""
    items = []
    comps = [root] + [o.component for o in root.occurrences]
    for c in comps:
        colls = [c.features.filletFeatures, c.features.chamferFeatures, c.features.removeFeatures,
                 c.features.combineFeatures, c.features.baseFeatures, c.features.extrudeFeatures,
                 c.features.moveFeatures, c.sketches, c.constructionPoints, c.constructionAxes,
                 c.constructionPlanes, c.jointOrigins]
        for coll in colls:
            for i in range(coll.count):
                f = coll.item(i)
                if f.name.startswith(prefix):
                    try:
                        idx = f.timelineObject.index
                    except Exception:
                        idx = 10 ** 6
                    items.append((idx, f))
    items.sort(key=lambda t: -t[0])
    n = 0
    for idx, f in items:
        if f.isValid:
            f.deleteMe()
            n += 1
    return n


def add_bodies(comp, feat_name, items):
    """items: list of (body_name, temp_body, material). One Base Feature per call."""
    bf = comp.features.baseFeatures.add()
    bf.name = feat_name
    bf.startEdit()
    made = []
    for name, tb, mat in items:
        b = comp.bRepBodies.add(tb, bf)
        made.append((b, name, mat))
    bf.finishEdit()
    out = []
    for b, name, mat in made:
        # bodies must be re-fetched after finishEdit
        out.append((name, mat))
    for i in range(bf.bodies.count):
        b = bf.bodies.item(i)
        name, mat = out[i]
        b.name = name
        if mat is not None:
            b.material = mat
    return [bf.bodies.item(i) for i in range(bf.bodies.count)]


# ---------------- checks ----------------
def all_bodies(root):
    res = []
    for o in root.occurrences:
        for b in o.component.bRepBodies:
            if b.isVisible or True:
                res.append((o, b))
    return res


def interference(des, root, only_prefix_bodies=None, ignore_pairs=()):
    """Interference between all bodies (proxies). If only_prefix_bodies is given, report only
    pairs where at least one body name starts with one of those prefixes."""
    coll = adsk.core.ObjectCollection.create()
    for o, b in all_bodies(root):
        coll.add(b.createForAssemblyContext(o))
    inp = des.createInterferenceInput(coll)
    inp.areCoincidentFacesIncluded = False
    res = des.analyzeInterference(inp)
    out = []
    def nm(e):
        c = e.assemblyContext.component if e.assemblyContext else e.parentComponent
        return c.name + "/" + e.name
    for r in res:
        a, b = nm(r.entityOne), nm(r.entityTwo)
        if only_prefix_bodies and not any(r.entityOne.name.startswith(p) or r.entityTwo.name.startswith(p)
                                          for p in only_prefix_bodies):
            continue
        if (a, b) in ignore_pairs or (b, a) in ignore_pairs:
            continue
        bb = r.interferenceBody.boundingBox
        out.append([a, b, round(r.interferenceBody.volume * 1000, 3),
                    [round(v * 10, 1) for v in (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z,
                                                bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z)]])
    return out


def link_mass(root):
    """{link: [mass_g, com_mm(xyz), n_bodies]} in world (= component) coordinates."""
    out = {}
    for o in root.occurrences:
        c = o.component
        if c.bRepBodies.count == 0:
            continue
        pp = c.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
        com = pp.centerOfMass
        out[c.name] = [round(pp.mass * 1000, 1), [round(com.x * 10, 2), round(com.y * 10, 2), round(com.z * 10, 2)],
                       c.bRepBodies.count]
    return out


def body_masses(comp):
    return {b.name: round(b.getPhysicalProperties().mass * 1000, 2) for b in comp.bRepBodies}


def frame_matrix(lx, ly, lz, t):
    """Matrix3D for a servo frame L (unit images of Lx, Ly, Lz) with origin t (mm)."""
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(P(*t), Vec(*lx), Vec(*ly), Vec(*lz))
    return m


def cut_bodies(comp, feat_name, target_name, tools):
    """Insert tool bodies (Base Feature feat_name+'_tools') and cut them from target body (Combine feat_name)."""
    target = comp.bRepBodies.itemByName(target_name)
    if target is None:
        raise RuntimeError("target body %s not in %s" % (target_name, comp.name))
    bf = comp.features.baseFeatures.add()
    bf.name = feat_name + "_tools"
    bf.startEdit()
    for i, tb in enumerate(tools):
        comp.bRepBodies.add(tb, bf)
    bf.finishEdit()
    coll = adsk.core.ObjectCollection.create()
    for i in range(bf.bodies.count):
        coll.add(bf.bodies.item(i))
    ci = comp.features.combineFeatures.createInput(target, coll)
    ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    ci.isKeepToolBodies = False
    cf = comp.features.combineFeatures.add(ci)
    cf.name = feat_name
    return cf


# ---------------- v2 helpers: rounded primitives, hulls, appearances ----------------
def cone(p1, r1, p2, r2):
    return TBM.createCylinderOrCone(P(*p1), r1 / 10.0, P(*p2), r2 / 10.0)


def _uv3(axis, u, v, a):
    if axis == "x":
        return (a, u, v)
    if axis == "y":
        return (u, a, v)
    return (u, v, a)


def rrect(axis, cu, cv, W, H, r, a0, a1):
    """Rounded rectangle (centre (cu,cv), size W along u, H along v, corner radius r) extruded a0..a1.
    axis 'y': (u,v)=(x,z); 'x': (u,v)=(y,z); 'z': (u,v)=(x,y)."""
    r = max(0.01, min(r, W / 2 - 0.01, H / 2 - 0.01))
    def bx(u0, u1, v0, v1):
        p, q = _uv3(axis, u0, v0, a0), _uv3(axis, u1, v1, a1)
        return box(p[0], q[0], p[1], q[1], p[2], q[2])
    b = bx(cu - W / 2 + r, cu + W / 2 - r, cv - H / 2, cv + H / 2)
    union(b, bx(cu - W / 2, cu + W / 2, cv - H / 2 + r, cv + H / 2 - r))
    for su in (-1, 1):
        for sv in (-1, 1):
            union(b, cylax(axis, (cu + su * (W / 2 - r), cv + sv * (H / 2 - r)), r, a0, a1))
    return b


def rrect_tube(axis, cu, cv, W, H, r, t, a0, a1):
    b = rrect(axis, cu, cv, W, H, r, a0, a1)
    return sub(b, rrect(axis, cu, cv, W - 2 * t, H - 2 * t, max(r - t, 0.3), a0 - 1, a1 + 1))


def convex_hull_2d(pts):
    pts = sorted(set((round(p[0], 4), round(p[1], 4)) for p in pts))
    if len(pts) < 3:
        return pts
    def cr(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 1e-9:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 1e-9:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def hull_shapes(axis, shapes, a0, a1, nseg=40):
    """Convex hull of circles ('c',(u,v),r) and rects ('r',u0,u1,v0,v1) extruded a0..a1 (polygonal circles)."""
    pts = []
    for s in shapes:
        if s[0] == "c":
            (u, v), r = s[1], s[2]
            for k in range(nseg):
                t = 2 * math.pi * k / nseg
                pts.append((u + r * math.cos(t) / math.cos(math.pi / nseg), v + r * math.sin(t) / math.cos(math.pi / nseg)))
        else:
            _, u0, u1, v0, v1 = s
            pts += [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
    return prism(axis, convex_hull_2d(pts), a0, a1)


def appearance(des, name, rgb):
    a = des.appearances.itemByName(name)
    if a is None:
        lib = app.materialLibraries.itemByName("Fusion Appearance Library")
        base = lib.appearances.itemByName("Plastic - Matte (Yellow)")
        a = des.appearances.addByCopy(base, name)
    for k in range(a.appearanceProperties.count):
        p = a.appearanceProperties.item(k)
        if p.objectType == adsk.core.ColorProperty.classType() and p.id in ("opaque_albedo", "generic_diffuse"):
            p.value = adsk.core.Color.create(int(rgb[0]), int(rgb[1]), int(rgb[2]), 255)
    return a


def palette(des, pv):
    return {r: appearance(des, "arm6_" + r, (pv("col_%s_r" % r), pv("col_%s_g" % r), pv("col_%s_b" % r)))
            for r in ("shell", "joint", "accent")}


def set_role(body, role, pal=None):
    a = body.attributes.itemByName("arm6", "role")
    if a:
        a.value = role
    else:
        body.attributes.add("arm6", "role", role)
    if pal is not None and role in pal:
        body.appearance = pal[role]


def remove_body(comp, body, feat_name):
    rf = comp.features.removeFeatures.add(body)
    rf.name = feat_name
    return rf


def fillet_all(comp, body, radius_mm, feat_name):
    """Constant-radius fillet on every edge of a body; returns the radius used or 0 if it failed."""
    for r in (radius_mm, radius_mm * 0.66, radius_mm * 0.4):
        try:
            edges = adsk.core.ObjectCollection.create()
            for e in body.edges:
                edges.add(e)
            fi = comp.features.filletFeatures.createInput()
            fi.addConstantRadiusEdgeSet(edges, adsk.core.ValueInput.createByReal(r / 10.0), True)
            f = comp.features.filletFeatures.add(fi)
            f.name = feat_name
            return r
        except Exception:
            continue
    return 0


ROLE_JOINT = ("srv_", "horn_", "idle_", "b6810", "b688", "b685", "b684", "b_MR106", "shaft_J2", "stub_shaft", "pin_J5",
              "j2_collar", "pulley_", "belt_", "base_plinth", "deck_ring", "j2_cap", "j3_cap", "j4_collar", "j5_cap",
              "gripper_body", "pinion", "wrist_camera", "camera_hood")
ROLE_ACCENT = ("badge_text", "led_lens", "accent_band", "pad_l", "pad_r")


def role_of(name):
    """v2 colour role of a body by name: 'shell' (#EDEDEA), 'joint' (graphite #2E3135), 'accent' (#1F6FEB)."""
    if name.startswith(ROLE_ACCENT):
        return "accent"
    if name.startswith(ROLE_JOINT):
        return "joint"
    return "shell"


def mat_for(name):
    """Material key for an arm6 body by name (servo envelopes / horns / idle discs keep theirs)."""
    if name.startswith(("srv_", "horn_", "idle_")):
        return None
    if name == "wrist_camera":
        return "camera"
    if name.startswith(("b6", "b68", "b_", "shaft", "stub", "pin_", "j2_collar")) or name in ("b684", "b685_outboard"):
        return "steel"
    if name.startswith("pulley"):
        return "alu"
    if name.startswith("belt"):
        return "rubber"
    if name.startswith("pad_"):
        return "tpu"
    return "petg"


def fix_materials(des, root, M):
    """Re-apply materials by body name. Deleting/recomputing earlier timeline features can reset
    Base Feature bodies to the component default (Steel); call this at the end of every rebuild."""
    fixed = []
    cam = des.materials.itemByName("camera_arm6")
    for o in root.occurrences:
        for b in o.component.bRepBodies:
            k = mat_for(b.name)
            if k is None:
                continue
            m = cam if k == "camera" else M[k]
            if m is not None and (b.material is None or b.material.name != m.name):
                b.material = m
                fixed.append(o.component.name + "/" + b.name)
    return fixed


def save_version(desc):
    return app.activeDocument.save(desc)
