"""Build sim/burgers.xml from the Fusion export (arm6/description/urdf/arm6_mujoco.xml).

The export stays untouched (it is regenerated from CAD). This script applies the
simulation-side servo model so it can be re-run after every re-export:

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
  * gripper force limited to GRIP_FORCE (servo torque-limit register), with damping

Usage:  python tools/make_sim_model.py
"""
import math, re, pathlib
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC = ROOT / "arm6/description/urdf/arm6_mujoco.xml"
DST = ROOT / "sim/burgers.xml"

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


def main():
    tree = ET.parse(SRC)
    m = tree.getroot()
    m.find("compiler").set("meshdir", str(pathlib.Path("../arm6/description/meshes")) + "/")
    opt = m.find("option")
    if opt is None:
        opt = ET.Element("option"); m.insert(1, opt)
    opt.set("timestep", "0.002")
    opt.set("integrator", "implicitfast")

    for j in m.iter("joint"):
        n = j.get("name")
        if n in SERVO:
            stall, w0, arm, fl = SERVO[n]
            j.set("armature", f"{arm}")
            j.set("damping", f"{stall / w0:.3f}")
            j.set("frictionloss", f"{fl}")
            j.set("actuatorgravcomp", "true")
        elif n in ("finger_l", "finger_r"):
            j.set("damping", "2")
            j.set("armature", "0.01")
    for b in m.iter("body"):
        if b.get("name") not in (None, "world"):
            b.set("gravcomp", "1")

    for a in m.find("actuator"):
        jn = a.get("joint")
        if jn in SERVO:
            stall, w0, _, _ = SERVO[jn]
            a.set("kp", f"{stall / math.radians(KP_ERR_DEG):.3f}")
            a.set("kv", "0")
            a.set("forcerange", f"{-stall} {stall}")
        elif jn == "finger_l":
            a.set("kp", f"{GRIP_KP}"); a.set("kv", f"{GRIP_KV}")
            a.set("forcerange", f"{-GRIP_FORCE} {GRIP_FORCE}")
    ET.indent(tree)
    DST.parent.mkdir(exist_ok=True)
    tree.write(DST, encoding="unicode")

    # pass 2: worst-case joint inertia (incl. armature) -> kv for ~critical damping
    import numpy as np, mujoco
    mm = mujoco.MjModel.from_xml_path(str(DST)); dd = mujoco.MjData(mm)
    names = list(SERVO)
    imax = np.zeros(len(names)); rng = np.random.default_rng(0)
    M = np.zeros((mm.nv, mm.nv))
    for _ in range(400):
        for n in names:
            jid = mm.joint(n).id
            dd.qpos[mm.jnt_qposadr[jid]] = rng.uniform(*mm.jnt_range[jid])
        mujoco.mj_forward(mm, dd); mujoco.mj_fullM(mm, dd, M)
        for i, n in enumerate(names):
            k = mm.jnt_dofadr[mm.joint(n).id]
            imax[i] = max(imax[i], M[k, k])
    for a in m.find("actuator"):
        jn = a.get("joint")
        if jn in SERVO:
            stall, w0, _, _ = SERVO[jn]
            kp = stall / math.radians(KP_ERR_DEG)
            kv = max(0.0, 2 * ZETA * math.sqrt(kp * imax[names.index(jn)]) - stall / w0)
            a.set("kv", f"{kv:.3f}")
    tree.write(DST, encoding="unicode")
    print("wrote", DST)
    for i, n in enumerate(names):
        print(f"  {n}: worst-case inertia {imax[i]:.4f} kg*m^2")


if __name__ == "__main__":
    main()
