"""10_selfcollision_map.py - arm6 v2 Block C: self-collision map over a joint grid.

Grid (02c prompt): j2 in {-100,-50,0,50,100}, j3 in {-110,-60,0,60,110,135}, j5 in {-110,-55,0,55,110},
j4 and j6 in {0,90,170}; j1 = 0, fingers closed. 5*6*5*3*3 = 1350 poses.
Each pose is driven through the as-built joints and checked with analyzeInterference over all bodies;
only pairs between different links are recorded (same-link bodies never move relative to each other).

Runner globals: CHUNK = (start, stop) pose indices, or MERGE = True to assemble the final file.
Partial results go to description\\_scm_parts\\<start>.json; MERGE writes
~\\Documents\\arm6\\description\\selfcollision_map.json.
Each call must stay under the MCP 60 s limit (~0.4 s per pose -> chunks of ~100).
"""
import sys, os, importlib, json, math, time, itertools
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)
import adsk.core, adsk.fusion

OUT_DIR = os.path.expanduser(r"~\Documents\arm6\description")
PART_DIR = os.path.join(OUT_DIR, "_scm_parts")
GRID = {"j2": [-100, -50, 0, 50, 100], "j3": [-110, -60, 0, 60, 110, 135], "j5": [-110, -55, 0, 55, 110],
        "j4": [0, 90, 170], "j6": [0, 90, 170]}
ORDER = ["j2", "j3", "j5", "j4", "j6"]
ALL = ["j1", "j2", "j3", "j4", "j5", "j6", "finger_l", "finger_r"]
CHUNK = globals().get("CHUNK", None)
MERGE = globals().get("MERGE", False)


def poses():
    return [dict(zip(ORDER, v)) for v in itertools.product(*[GRID[k] for k in ORDER])]


def set_pose(J, pose):
    for n in ALL:
        v = pose.get(n, 0.0)
        jm = J[n].jointMotion
        if n.startswith("finger"):
            jm.slideValue = v / 10.0
        else:
            jm.rotationValue = math.radians(v)


def check(des, root):
    coll = adsk.core.ObjectCollection.create()
    for o, b in L.all_bodies(root):
        coll.add(b.createForAssemblyContext(o))
    inp = des.createInterferenceInput(coll)
    inp.areCoincidentFacesIncluded = False
    res = des.analyzeInterference(inp)
    pairs = []
    for r in res:
        a, b = r.entityOne, r.entityTwo
        la, lb = a.parentComponent.name, b.parentComponent.name
        if la == lb:
            continue
        pairs.append([la, lb, a.name, b.name, round(r.interferenceBody.volume * 1000, 1)])
    return pairs


def run(context):
    des = L.design()
    root = des.rootComponent
    P = poses()
    if MERGE:
        out = []
        for f in sorted(os.listdir(PART_DIR), key=lambda s: int(s.split(".")[0])):
            out += json.load(open(os.path.join(PART_DIR, f)))
        out.sort(key=lambda r: r["i"])
        assert [r["i"] for r in out] == list(range(len(P))), "missing poses"
        coll = [r for r in out if r["pairs"]]
        link_pairs = {}
        for r in coll:
            for lp in {tuple(sorted(p[:2])) for p in r["pairs"]}:
                link_pairs["-".join(lp)] = link_pairs.get("-".join(lp), 0) + 1
        by_j3 = {str(v): sum(1 for r in coll if r["q"]["j3"] == v) for v in GRID["j3"]}
        by_j2 = {str(v): sum(1 for r in coll if r["q"]["j2"] == v) for v in GRID["j2"]}
        doc = {"robot": "arm6", "version": "v2", "source": "Fusion arm6 v2 (09_styling), 10_selfcollision_map.py",
               "method": "analyzeInterference on all bodies (visual-detail B-rep), pairs between different links",
               "units": {"q": "deg", "volume": "mm3"}, "fixed": {"j1": 0, "finger_l": 0, "finger_r": 0},
               "grid": GRID, "order": ORDER, "n_poses": len(P), "n_colliding": len(coll),
               "summary": {"link_pairs": dict(sorted(link_pairs.items(), key=lambda t: -t[1])),
                           "colliding_by_j3": by_j3, "colliding_by_j2": by_j2},
               "poses": out}
        p = os.path.join(OUT_DIR, "selfcollision_map.json")
        json.dump(doc, open(p, "w"), indent=0)
        print(json.dumps({"written": p, "n": len(P), "colliding": len(coll), "summary": doc["summary"]}))
        return
    J = {j.name: j for j in root.asBuiltJoints}
    a, b = CHUNK
    os.makedirs(PART_DIR, exist_ok=True)
    t0 = time.time()
    res = []
    for i in range(a, min(b, len(P))):
        set_pose(J, P[i])
        pairs = check(des, root)
        pairs.sort(key=lambda p: -p[4])
        res.append({"i": i, "q": P[i], "pairs": pairs})
    set_pose(J, {})
    json.dump(res, open(os.path.join(PART_DIR, "%d.json" % a), "w"))
    print(json.dumps({"chunk": [a, b], "done": len(res), "colliding": sum(1 for r in res if r["pairs"]),
                      "s": round(time.time() - t0, 1)}))
