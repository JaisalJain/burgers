"""08_joints.py - arm6 M8: joints j1..j6 (revolute) + finger_l / finger_r (slider), limits, sign check.

Rerunnable: deletes joints named j1..j6, finger_l, finger_r and its own "M8_" items, then recreates them.
As-built joints: occurrenceOne = CHILD, occurrenceTwo = PARENT. The position comes from the skeleton
construction points (P_j1, P_j2, P_j3, P_j4, P_wc, P_j6, P_tcp), so the origins sit exactly on the axes.
Positive j2/j3/j5 tilt the arm toward +X (checked by driving +10 deg and reading the TCP x).
finger_l / finger_r slide along +Y / -Y (joint geometry on sketch lines), both 0..grip_hi (0 = closed).
The sweep checks are in 08b_sweep.py.
"""
import sys, os, importlib, json, math
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)
import adsk.core, adsk.fusion

JD = adsk.fusion.JointDirections
JOINTS = [  # name, parent, child, point, axis, limit params
    ("j1", "base_link", "link1", "P_j1", "z", ("j1_lo", "j1_hi")),
    ("j2", "link1", "link2", "P_j2", "y", ("j2_lo", "j2_hi")),
    ("j3", "link2", "link3", "P_j3", "y", ("j3_lo", "j3_hi")),
    ("j4", "link3", "link4", "P_j4", "z", ("j4_lo", "j4_hi")),
    ("j5", "link4", "link5", "P_wc", "y", ("j5_lo", "j5_hi")),
    ("j6", "link5", "link6", "P_j6", "z", ("j6_lo", "j6_hi")),
]
NAMES = [j[0] for j in JOINTS] + ["finger_l", "finger_r"]
# Limits reduced by the M8 interference sweeps (design values stay in the yaml):
#   j5: the gripper body (camera strip / servo strip) reaches the forearm at |j5| >= 112 deg for some j6;
#       free for every j6 (10 deg steps) up to |j5| = 110.
AS_BUILT_LIMITS_DEG = {"j5": (-110, 110)}


def tcp_world(root, pv):
    occ = {o.component.name: o for o in root.occurrences}
    p = adsk.core.Point3D.create(0, 0, (pv("z_wc") + pv("d6")) / 10.0)
    p.transformBy(occ["link6"].transform2)
    return [round(p.x * 10, 3), round(p.y * 10, 3), round(p.z * 10, 3)]


def run(context):
    des = L.design()
    root = des.rootComponent
    pv = L.params(des)
    for coll in (root.asBuiltJoints, root.joints):
        for i in range(coll.count - 1, -1, -1):
            if coll.item(i).name in NAMES:
                coll.item(i).deleteMe()
    L.clear_prefix(root, "M8_")
    occ = {o.component.name: o for o in root.occurrences}
    occ["base_link"].isGrounded = True

    made = {}
    for name, par, ch, pt, ax, (lo, hi) in JOINTS:
        g = adsk.fusion.JointGeometry.createByPoint(root.constructionPoints.itemByName(pt))
        ji = root.asBuiltJoints.createInput(occ[ch], occ[par], g)
        ji.setAsRevoluteJointMotion(JD.ZAxisJointDirection if ax == "z" else JD.YAxisJointDirection)
        j = root.asBuiltJoints.add(ji)
        j.name = name
        rl = j.jointMotion.rotationLimits
        lo_v, hi_v = pv(lo), pv(hi)       # angle params are already radians internally
        if name in AS_BUILT_LIMITS_DEG:   # interference-reduced limits (M8)
            lo_v = max(lo_v, math.radians(AS_BUILT_LIMITS_DEG[name][0]))
            hi_v = min(hi_v, math.radians(AS_BUILT_LIMITS_DEG[name][1]))
        rl.isMinimumValueEnabled = True
        rl.minimumValue = lo_v
        rl.isMaximumValueEnabled = True
        rl.maximumValue = hi_v
        made[name] = j
    # sliders: joint geometry on a sketch line from P_tcp along +Y (finger_l) or -Y (finger_r);
    # the line direction is the joint's primary (Z) axis, so both sliders run 0..grip_hi outward.
    sk = root.sketches.add(root.xYConstructionPlane)
    sk.name = "M8_sk_fingers"
    z_t = pv("z_wc") + pv("d6")
    lines = {}
    for name, sy in (("finger_l", 1), ("finger_r", -1)):
        a = sk.modelToSketchSpace(L.P(0, 0, z_t))
        b = sk.modelToSketchSpace(L.P(0, sy * 10, z_t))
        lines[name] = sk.sketchCurves.sketchLines.addByTwoPoints(a, b)
    sk.isLightBulbOn = False
    for name in ("finger_l", "finger_r"):
        g = adsk.fusion.JointGeometry.createByCurve(lines[name], adsk.fusion.JointKeyPointTypes.StartKeyPoint)
        ji = root.asBuiltJoints.createInput(occ[name], occ["link6"], g)
        ji.setAsSliderJointMotion(JD.ZAxisJointDirection)
        j = root.asBuiltJoints.add(ji)
        j.name = name
        sl = j.jointMotion.slideLimits
        sl.isMinimumValueEnabled = True
        sl.minimumValue = pv("grip_lo") / 10.0
        sl.isMaximumValueEnabled = True
        sl.maximumValue = pv("grip_hi") / 10.0
        made[name] = j

    # sign checks
    rep = {"tcp_zero": tcp_world(root, pv), "sign": {}}
    for name in ("j2", "j3", "j5"):
        made[name].jointMotion.rotationValue = math.radians(10)
        adsk.doEvents()
        rep["sign"][name] = tcp_world(root, pv)
        made[name].jointMotion.rotationValue = 0
    for name in ("finger_l", "finger_r"):
        made[name].jointMotion.slideValue = 1.0   # 10 mm
        adsk.doEvents()
        rep["sign"][name + "_+10mm_y"] = round(occ[name].transform2.translation.y * 10, 3)
        made[name].jointMotion.slideValue = 0
    adsk.doEvents()
    rep["tcp_back_to_zero"] = tcp_world(root, pv)
    rep["joints"] = {n: [j.occurrenceOne.component.name, j.occurrenceTwo.component.name] for n, j in made.items()}
    print(json.dumps(rep))
