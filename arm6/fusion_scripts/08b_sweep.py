"""08b_sweep.py - arm6 M8: drive the joints and run interference checks.

Usage from a runner: set g['JOBS'] = [pose, ...] where pose = {"j3": 135, "j5": -115, "finger_l": 30, ...}
(revolute in degrees, sliders in mm), then call run(). Joints not named in a pose are set to 0.
Prints {pose_label: [[bodyA, bodyB, mm3], ...]} for the poses that collide, plus timing.
Everything is reset to zero at the end. Read-only apart from the joint values.
"""
import sys, os, importlib, json, math, time
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import arm6lib as L
importlib.reload(L)

JOBS = globals().get("JOBS", [{}])
ALL = ["j1", "j2", "j3", "j4", "j5", "j6", "finger_l", "finger_r"]


def set_pose(J, pose):
    for n in ALL:
        v = pose.get(n, 0.0)
        jm = J[n].jointMotion
        if n.startswith("finger"):
            jm.slideValue = v / 10.0
        else:
            jm.rotationValue = math.radians(v)


def run(context):
    des = L.design()
    root = des.rootComponent
    J = {j.name: j for j in root.asBuiltJoints}
    t0 = time.time()
    hits = {}
    for pose in JOBS:
        set_pose(J, pose)
        # verify the solver accepted the values
        for n, v in pose.items():
            jm = J[n].jointMotion
            got = jm.slideValue * 10 if n.startswith("finger") else math.degrees(jm.rotationValue)
            if abs(got - v) > 1e-6:
                raise RuntimeError("joint %s rejected value %s (got %s)" % (n, v, got))
        res = [[r[0], r[1], r[2]] for r in L.interference(des, root)]
        if res:
            hits[",".join("%s=%g" % kv for kv in sorted(pose.items())) or "zero"] = res
    set_pose(J, {})
    print(json.dumps({"n": len(JOBS), "seconds": round(time.time() - t0, 1), "hits": hits}))
