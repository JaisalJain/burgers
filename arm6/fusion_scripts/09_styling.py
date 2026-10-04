"""09_styling.py - arm6 v2 Block B: cosmetic overlay ("cobot white").

Rerunnable: deletes its own features (prefix "M9_") and re-applies. Run AFTER 07 (it fillets bodies that
07 has cut). If any of 03..07 is rerun, clear M9_ first (the runner does), then rerun 07 and this.

Steps (runner sets STEPS; default = all except fillets):
  "roles"   - palette appearances arm6_shell / arm6_joint / arm6_accent from the col_* parameters, and the
              attribute arm6/role on every body (used by 11_export_urdf.py to split the visual meshes)
  "badge"   - BADGE_TEXT ("Burgers", display name since v2.1; files/components stay "arm6") embossed 0.6 mm on the flat +X badge of the base (sketch text, accent body badge_text)
  "fillet:<link>" - R1.5 fillets on the external convex edges of that link's printed shell bodies (edges
              >= 12 mm between faces >= 60 mm2, i.e. the silhouette edges; greedy chunks, failed edges remembered; ~40 s per call, call
              again to continue). Reports filleted / failed / left.
"""
import sys, os, importlib, json, math, time
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)
import adsk.core, adsk.fusion

PFX = "M9_"
BADGE_TEXT = "Burgers"
STEPS = globals().get("STEPS", ["clear", "roles", "badge"])

JOINT, ACCENT = L.ROLE_JOINT, L.ROLE_ACCENT      # role table lives in arm6lib (shared with 11_export_urdf.py)

# printed shell bodies that get fillets, per link
FILLET = {
    "base_link": ["base_plinth", "base_shell"],
    "link1": ["turret"],
    "link2": ["upper_arm"],
    "link3": ["elbow_bracket"],
    "link4": ["forearm"],
    "link5": ["wrist_bracket"],
    "link6": ["gripper_body"],
    "fingers": ["finger_l", "finger_r"],
}


def role_of(name):
    return L.role_of(name)


def do_roles(des, root, pv):
    pal = L.palette(des, pv)
    out = {"shell": 0, "joint": 0, "accent": 0}
    for o in root.occurrences:
        for b in o.component.bRepBodies:
            r = role_of(b.name)
            L.set_role(b, r, pal)
            out[r] += 1
    # occurrence colour overrides from Phase 2 would hide the body appearances
    for o in root.occurrences:
        try:
            o.appearance = None
        except Exception:
            pass
    return out


def do_badge(des, root, pv):
    ob = L.occ_of(root, "base_link")
    comp = ob.component
    xf = pv("badge_x")
    pi = comp.constructionPlanes.createInput()
    pi.setByOffset(comp.yZConstructionPlane, adsk.core.ValueInput.createByReal(xf / 10.0))
    pl = comp.constructionPlanes.add(pi)
    pl.name = PFX + "badge_plane"
    sk = comp.sketches.add(pl)
    sk.name = PFX + "badge"
    n = sk.xDirection.crossProduct(sk.yDirection)
    sgn = 1.0 if n.x > 0 else -1.0
    a = sk.modelToSketchSpace(L.P(xf, -18.0, 31.5))
    b = sk.modelToSketchSpace(L.P(xf, 18.0, 31.5))
    path = sk.sketchCurves.sketchLines.addByTwoPoints(a, b)
    path.isConstruction = True
    ti = sk.sketchTexts.createInput2(BADGE_TEXT, pv("badge_txt_h") / 10.0)
    ti.setAsAlongPath(path, True, adsk.core.HorizontalAlignments.CenterHorizontalAlignment, 0)
    ti.fontName = "Arial"
    txt = sk.sketchTexts.add(ti)
    ei = comp.features.extrudeFeatures.createInput(txt, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(sgn * 0.06))
    ext = comp.features.extrudeFeatures.add(ei)
    ext.name = PFX + "badge_text"
    bodies = [ext.bodies.item(i) for i in range(ext.bodies.count)]
    M = L.std_materials(des, pv)
    pal = L.palette(des, pv)
    # one body per glyph (disjoint glyphs cannot be joined); sort along +Y = reading order from +X
    bodies.sort(key=lambda x: x.boundingBox.minPoint.y)
    for k, tb in enumerate(bodies):
        tb.name = "badge_text_%d" % (k + 1)
        tb.material = M["petg"]
        L.set_role(tb, "accent", pal)
    bb = ext.bodies.item(0).boundingBox
    for tb in bodies:
        bb.combine(tb.boundingBox)
    mass = sum(tb.physicalProperties.mass for tb in bodies)
    return {"sketch_normal_x": round(n.x, 3), "x_dir": [round(v, 3) for v in (sk.xDirection.x, sk.xDirection.y, sk.xDirection.z)],
            "bbox_mm": [round(v * 10, 2) for v in (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z, bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z)],
            "glyph_bodies": len(bodies), "mass_g": round(mass * 1000, 2)}


def _key(e):
    ev = e.evaluator
    ok, p0, p1 = ev.getParameterExtents()
    ok, mp = ev.getPointAtParameter((p0 + p1) / 2)
    return "%.2f,%.2f,%.2f" % (mp.x * 10, mp.y * 10, mp.z * 10), mp


def candidates(body, failed, min_len=12.0, min_area=60.0):
    """Convex, non-tangent edges >= min_len whose faces are >= min_area (skips wall ends, slots, holes)."""
    out = []
    for e in body.convexEdges:
        if e.length * 10 < min_len or e.faces.count != 2:
            continue
        f0, f1 = e.faces.item(0), e.faces.item(1)
        if min(f0.area, f1.area) * 100 < min_area:
            continue
        k, mp = _key(e)
        if k in failed:
            continue
        ok0, n0 = f0.evaluator.getNormalAtPoint(mp)
        ok1, n1 = f1.evaluator.getNormalAtPoint(mp)
        if ok0 and ok1 and n0.angleTo(n1) < math.radians(10):
            continue
        out.append((k, e))
    return out


def fillet_edges(comp, bname, edges, r_mm, name):
    """Fillet; keep it only if the body survives sanely: one lump, and the volume drop is no more than a
    fillet can remove ((1 - pi/4) r^2 per mm of edge, x1.5 + 20 mm3). Fusion can report a healthy fillet
    that has thrown most of a thin-walled body away, so this check is essential."""
    try:
        body = comp.bRepBodies.itemByName(bname)
        v0, nb0 = body.volume * 1000, comp.bRepBodies.count
        lsum = sum(e.length * 10 for e in edges)
        coll = adsk.core.ObjectCollection.create()
        for e in edges:
            coll.add(e)
        fi = comp.features.filletFeatures.createInput()
        fi.addConstantRadiusEdgeSet(coll, adsk.core.ValueInput.createByReal(r_mm / 10.0), False)
        f = comp.features.filletFeatures.add(fi)
        f.name = name
    except Exception:
        return False
    body = comp.bRepBodies.itemByName(bname)
    dv = v0 - (body.volume * 1000 if body else 0)
    ok = (body is not None and body.lumps.count == 1 and comp.bRepBodies.count == nb0
          and -1.0 <= dv <= 1.5 * (1 - math.pi / 4) * r_mm ** 2 * lsum + 20.0)
    if not ok:
        f.deleteMe()
    return ok


def fillet_body(des, comp, bname, r_mm=1.5, budget=40.0):
    """Greedy chunked fillet: try all candidates, halve the chunk on failure, recompute after each success.
    Failed single edges are remembered in a design attribute so a later call continues where this stopped."""
    t0 = time.time()
    attr = des.attributes.itemByName("arm6", "fillet_failed_" + comp.name + "_" + bname)
    failed = set(json.loads(attr.value)) if attr else set()
    done, nfeat, chunk = 0, 0, None
    while time.time() - t0 < budget:
        body = comp.bRepBodies.itemByName(bname)
        cands = candidates(body, failed)
        if not cands:
            break
        chunk = len(cands) if chunk is None else max(1, min(chunk, len(cands)))
        sel = cands[:chunk]
        nfeat_name = PFX + "fillet_%s_%d" % (bname, len([f for f in comp.features.filletFeatures if f.name.startswith(PFX + "fillet_" + bname)]))
        if fillet_edges(comp, bname, [e for k, e in sel], r_mm, nfeat_name):
            done += len(sel)
            nfeat += 1
            chunk = len(cands)      # try big again
        elif chunk == 1:
            failed.add(sel[0][0])
        else:
            chunk = max(1, chunk // 2)
    body = comp.bRepBodies.itemByName(bname)
    left = len(candidates(body, failed))
    val = json.dumps(sorted(failed))
    if attr:
        attr.value = val
    else:
        des.attributes.add("arm6", "fillet_failed_" + comp.name + "_" + bname, val)
    return {"filleted_edges": done, "features": nfeat, "failed": len(failed), "left": left, "s": round(time.time() - t0, 1)}


def do_fillet(des, root, link, budget=40.0):
    res = {}
    links = ["finger_l", "finger_r"] if link == "fingers" else [link]
    t0 = time.time()
    for ln in links:
        comp = L.occ_of(root, ln).component
        for bn in FILLET[link]:
            if comp.bRepBodies.itemByName(bn) is None:
                continue
            res[ln + "/" + bn] = fillet_body(des, comp, bn, 1.5, max(5.0, budget - (time.time() - t0)))
    return res


def run(context):
    des = L.design()
    root = des.rootComponent
    pv = L.params(des)
    rep = {}
    for st in STEPS:
        if st == "clear":
            rep["cleared"] = L.clear_prefix(root, PFX)
            for i in range(des.attributes.count - 1, -1, -1):
                a = des.attributes.item(i)
                if a.groupName == "arm6" and a.name.startswith("fillet_failed_"):
                    a.deleteMe()
        elif st == "roles":
            rep["roles"] = do_roles(des, root, pv)
        elif st == "badge":
            rep["badge"] = do_badge(des, root, pv)
        elif st.startswith("clear:"):
            # v2.2: drop only this link's M9 fillets (+ failed-edge memory) before its bodies are rebuilt
            link = st.split(":", 1)[1]
            comps = ["finger_l", "finger_r"] if link == "fingers" else [link]
            n = 0
            for ln in comps:
                for bn in FILLET[link]:
                    n += L.clear_prefix(root, PFX + "fillet_" + bn)
                    a = des.attributes.itemByName("arm6", "fillet_failed_" + ln + "_" + bn)
                    if a:
                        a.deleteMe()
            rep[st] = n
        elif st.startswith("fillet:"):
            rep[st] = do_fillet(des, root, st.split(":", 1)[1])
    print(json.dumps(rep))
