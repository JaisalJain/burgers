"""Build sim/burgers.xml from the Fusion export (arm6/description/urdf/arm6_mujoco.xml).

The export stays untouched (it is regenerated from CAD). This script applies the
simulation-side model so it can be re-run after every re-export:

Servo model
  * actuator stiffness kp   : stall torque reached at KP_ERR_DEG of position error
  * joint damping            : stall / no-load speed = the motor's torque-speed line
                              (back-EMF). Applied after the torque clamp, so the joint
                              cannot run faster than the real servo.
  * actuator damping   kv   : extra damping so the loop is ~critically damped
                              (zeta 0.9 at the joint's worst-case inertia)
  * joint armature          : reflected rotor inertia (estimate, identify on hardware)
  * joint frictionloss      : gear friction (estimate)
  * gravity compensation    : bodies gravcomp=1 routed through the actuators
                              (actuatorgravcomp), which mimics the servo's internal
                              integral action: no droop, but it still counts against
                              the torque limit
  * gripper force limited to GRIP_FORCE (servo torque-limit register); finger damping sets a
    realistic closing speed and a stiff equality couples the fingers like the real rack

Collision model
  * each link's ``<link>_col.stl`` is convex-decomposed with CoACD (<= 16 hulls, threshold
    per link). Hulls are cached in sim/assets/collision/ with a manifest (source hash +
    parameters) and only recomputed when either changes, so the script is idempotent.
  * fingers collide through primitive boxes (plate + TPU pad); pads get high friction,
    condim 4 and stiff solref/solimp for stable grasps.

Mass allowance
  * EXTRA_MASS_G (screws, heat-set inserts, cables) is spread over the moving links by
    scaling each link's mass and inertia by the same factor. kv is computed afterwards.

Usage:  python tools/make_sim_model.py [--out PATH] [--extra-mass-g 60] [--recompute]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import pathlib
import xml.etree.ElementTree as ET

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC = ROOT / "arm6/description/urdf/arm6_mujoco.xml"
MESHES = ROOT / "arm6/description/meshes"
DST = ROOT / "sim/burgers.xml"
HULL_DIR = ROOT / "sim/assets/collision"

KP_ERR_DEG = 5.0
ZETA = 0.9
# joint: (stall N*m at joint, no-load speed rad/s at joint, armature kg*m^2, frictionloss N*m)
SERVO = {
    "j1": (2.94, 4.72, 0.02, 0.05),
    "j2": (8.82, 3.94, 0.08, 0.10),   # STS3250 x 2:1 belt (eta 0.9)
    "j3": (4.90, 7.87, 0.02, 0.05),
    "j4": (2.94, 4.72, 0.02, 0.03),
    "j5": (2.94, 4.72, 0.02, 0.03),
    "j6": (2.94, 4.72, 0.02, 0.02),
}
GRIP_FORCE = 20.0     # N, torque-limited (needs 5.9 N per finger)
GRIP_KP, GRIP_KV = 2000.0, 40.0
# Finger damping (both fingers): with the 20 N force limit the free closing speed is about
# 20 / (GRIP_KV + 2 * FINGER_DAMPING) = 45 mm/s per finger, close to the STS3215's no-load rack
# speed (4.72 rad/s x 10 mm pitch radius = 47 mm/s); at stall the full 20 N squeezes the part.
FINGER_DAMPING = 200.0
# The rack-and-pinion couples the fingers rigidly: stiff finger_r = finger_l equality.
FINGER_EQ = dict(solref="0.004 1", solimp="0.99 0.999 0.0005")

EXTRA_MASS_G = 60.0   # unmodelled screws / inserts / cables, spread over the moving links
MOVING = ("link1", "link2", "link3", "link4", "link5", "link6", "finger_l", "finger_r")

# CoACD per link: concavity threshold and hull cap (tuned against selfcollision_map.json)
COACD_LINKS = ("base_link", "link1", "link2", "link3", "link4", "link5", "link6")
COACD = {ln: dict(threshold=0.05, max_convex_hull=16) for ln in COACD_LINKS}
COACD_SEED = 0

# Finger collision boxes in the finger body frame (origin = TCP at q=0), metres, from the
# finger_l shell/accent mesh sections: plate y 2.2..5.2, z -28..+20.9 ; pad y 0.2..2.2, z +-17.5
FINGER_BOXES = {
    "plate": dict(x=0.010, y=(0.0022, 0.0052), z=(-0.028, 0.0209)),
    "pad": dict(x=0.009, y=(0.0002, 0.0022), z=(-0.0175, 0.0175)),
}
# Wrist camera on link6. MuJoCo cameras look along local -Z, so a 180 deg turn about X makes the
# optical axis link6 +Z (toward the fingertips); image up = link6 -Y. The yaml gives the lens
# aperture at z = 45 mm +-3 mm (estimate); at 45 mm the fingertips' inner edge projects 12 px
# outside a 640x480 / 80 deg-diagonal image, so the aperture is placed at the -3 mm bound
# (42 mm), where the fingertips enter the image edge as designed.
WRIST_CAM = dict(name="wrist_cam", pos="0.035 0 0.042", quat="0 1 0 0", fovy="53.4")
PAD_CONTACT = dict(friction="1.0 0.02 0.001", condim="4", solref="0.004 1",
                   solimp="0.95 0.99 0.001", priority="1")


def _sha(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def collision_hulls(recompute: bool = False) -> dict[str, list[str]]:
    """Return {link: [hull stl file names]}; run CoACD only for links whose source/params changed."""
    HULL_DIR.mkdir(parents=True, exist_ok=True)
    man_path = HULL_DIR / "manifest.json"
    manifest = json.loads(man_path.read_text()) if man_path.exists() else {}
    out = {}
    for ln in COACD_LINKS:
        src = MESHES / f"{ln}_col.stl"
        key = dict(source_sha256=_sha(src), seed=COACD_SEED, **COACD[ln])
        entry = manifest.get(ln)
        files_ok = entry and all((HULL_DIR / f).exists() for f in entry["files"])
        if recompute or not files_ok or {k: entry.get(k) for k in key} != key:
            import coacd
            import trimesh
            coacd.set_log_level("error")
            for old in HULL_DIR.glob(f"{ln}_h*.stl"):
                old.unlink()
            mesh = trimesh.load(src)
            parts = coacd.run_coacd(coacd.Mesh(mesh.vertices, mesh.faces), seed=COACD_SEED, **COACD[ln])
            files = []
            for i, (v, f) in enumerate(parts):
                name = f"{ln}_h{i:02d}.stl"
                trimesh.Trimesh(v, f).convex_hull.export(HULL_DIR / name)
                files.append(name)
            entry = dict(key, files=files)
            manifest[ln] = entry
            print(f"  CoACD {ln}: {len(files)} hulls")
        out[ln] = entry["files"]
    man_path.write_text(json.dumps(manifest, indent=1, sort_keys=True) + "\n")
    return out


def _fmt(v) -> str:
    return " ".join(f"{x:.6g}" for x in v)


def build_tree(out: pathlib.Path, extra_mass_g: float, recompute: bool) -> ET.ElementTree:
    """Apply servo model, collision model and mass allowance to the export (pass 1)."""
    tree = ET.parse(SRC)
    m = tree.getroot()
    # all mesh paths relative to the repo root, which is reached from the output file's dir
    m.find("compiler").set("meshdir", os.path.relpath(ROOT, out.parent).replace(os.sep, "/") + "/")
    opt = m.find("option")
    if opt is None:
        opt = ET.Element("option")
        m.insert(1, opt)
    opt.set("timestep", "0.002")
    opt.set("integrator", "implicitfast")
    opt.set("cone", "elliptic")
    opt.set("impratio", "10")

    asset = m.find("asset")
    mesh_rel = os.path.relpath(MESHES, ROOT).replace(os.sep, "/")
    for me in list(asset):
        f = me.get("file")
        if me.get("name", "").endswith("_col"):
            asset.remove(me)          # replaced by hulls / boxes below
        else:
            me.set("file", f"{mesh_rel}/{f}")
    hull_rel = os.path.relpath(HULL_DIR, ROOT).replace(os.sep, "/")
    hulls = collision_hulls(recompute)
    for ln, files in hulls.items():
        for f in files:
            asset.append(ET.Element("mesh", name=f[:-4], file=f"{hull_rel}/{f}", scale="0.001 0.001 0.001"))

    # servo model
    for j in m.iter("joint"):
        n = j.get("name")
        if n in SERVO:
            stall, w0, arm, fl = SERVO[n]
            j.set("armature", f"{arm}")
            j.set("damping", f"{stall / w0:.3f}")
            j.set("frictionloss", f"{fl}")
            j.set("actuatorgravcomp", "true")
        elif n in ("finger_l", "finger_r"):
            j.set("damping", f"{FINGER_DAMPING:g}")
            j.set("armature", "0.01")
    for eq in m.find("equality"):
        if {eq.get("joint1"), eq.get("joint2")} == {"finger_l", "finger_r"}:
            for k, v in FINGER_EQ.items():
                eq.set(k, v)

    # moving-link total mass (before allowance) for proportional scaling
    total = sum(float(b.find("inertial").get("mass")) for b in m.iter("body") if b.get("name") in MOVING)
    scale = 1.0 + extra_mass_g * 1e-3 / total
    for b in m.iter("body"):
        name = b.get("name")
        if name in (None, "world"):
            continue
        b.set("gravcomp", "1")
        if name == "link6":
            b.append(ET.Element("camera", **WRIST_CAM))
        if name in MOVING:
            inert = b.find("inertial")
            inert.set("mass", f"{float(inert.get('mass')) * scale:.6g}")
            inert.set("diaginertia", _fmt(np.array(inert.get("diaginertia").split(), float) * scale))
        # collision geometry
        for g in list(b.findall("geom")):
            if g.get("name") == f"{name}_col":
                idx = list(b).index(g)
                b.remove(g)
                if name in hulls:
                    for k, f in enumerate(hulls[name]):
                        b.insert(idx + k, ET.Element(
                            "geom", name=f"{name}_col{k:02d}", type="mesh", mesh=f[:-4], pos=g.get("pos", "0 0 0"),
                            group="3", contype="1", conaffinity="1", rgba="0.8 0.3 0.3 0.4"))
                elif name in ("finger_l", "finger_r"):
                    sgn = 1.0 if name == "finger_l" else -1.0
                    for k, (part, bx) in enumerate(FINGER_BOXES.items()):
                        y0, y1 = bx["y"]
                        z0, z1 = bx["z"]
                        attrs = dict(name=f"{name}_{part}", type="box",
                                     pos=_fmt([0, sgn * (y0 + y1) / 2, (z0 + z1) / 2]),
                                     size=_fmt([bx["x"], (y1 - y0) / 2, (z1 - z0) / 2]),
                                     group="3", contype="1", conaffinity="1", rgba="0.2 0.4 0.9 0.4")
                        if part == "pad":
                            attrs.update(PAD_CONTACT)
                        b.insert(idx + k, ET.Element("geom", **attrs))

    for a in m.find("actuator"):
        jn = a.get("joint")
        if jn in SERVO:
            stall, w0, _, _ = SERVO[jn]
            a.set("kp", f"{stall / math.radians(KP_ERR_DEG):.3f}")
            a.set("kv", "0")
            a.set("forcerange", f"{-stall} {stall}")
        elif jn == "finger_l":
            a.set("kp", f"{GRIP_KP}")
            a.set("kv", f"{GRIP_KV}")
            a.set("forcerange", f"{-GRIP_FORCE} {GRIP_FORCE}")
    return tree


def worst_case_inertia(path: pathlib.Path, names: list[str]) -> np.ndarray:
    """Max diagonal of the joint-space inertia (incl. armature) over random in-limit poses."""
    import mujoco
    mm = mujoco.MjModel.from_xml_path(str(path))
    dd = mujoco.MjData(mm)
    imax = np.zeros(len(names))
    rng = np.random.default_rng(0)
    M = np.zeros((mm.nv, mm.nv))
    for _ in range(400):
        for n in names:
            jid = mm.joint(n).id
            dd.qpos[mm.jnt_qposadr[jid]] = rng.uniform(*mm.jnt_range[jid])
        mujoco.mj_forward(mm, dd)
        mujoco.mj_fullM(mm, dd, M)
        for i, n in enumerate(names):
            k = mm.jnt_dofadr[mm.joint(n).id]
            imax[i] = max(imax[i], M[k, k])
    return imax


def main(out: pathlib.Path = DST, extra_mass_g: float = EXTRA_MASS_G, recompute: bool = False) -> pathlib.Path:
    """Generate the sim model at ``out``; returns the path."""
    out = pathlib.Path(out).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    tree = build_tree(out, extra_mass_g, recompute)
    ET.indent(tree)
    tree.write(out, encoding="unicode")

    # pass 2: worst-case joint inertia (incl. armature and mass allowance) -> kv for ~critical damping
    names = list(SERVO)
    imax = worst_case_inertia(out, names)
    for a in tree.getroot().find("actuator"):
        jn = a.get("joint")
        if jn in SERVO:
            stall, w0, _, _ = SERVO[jn]
            kp = stall / math.radians(KP_ERR_DEG)
            kv = max(0.0, 2 * ZETA * math.sqrt(kp * imax[names.index(jn)]) - stall / w0)
            a.set("kv", f"{kv:.3f}")
    tree.write(out, encoding="unicode")
    print("wrote", out)
    for i, n in enumerate(names):
        print(f"  {n}: worst-case inertia {imax[i]:.4f} kg*m^2")
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=pathlib.Path, default=DST)
    ap.add_argument("--extra-mass-g", type=float, default=EXTRA_MASS_G)
    ap.add_argument("--recompute", action="store_true", help="force CoACD re-decomposition")
    args = ap.parse_args()
    main(args.out, args.extra_mass_g, args.recompute)
