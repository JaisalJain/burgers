# Reference kinematic model from Phase 1 (closed-form FK/IK, primitive-inertia URDF generator).
# Kinematics match the as-built arm exactly; masses here are Phase 1 estimates (use the MJCF for dynamics).
"""
Phase 1 reference model for the 6-DOF arm.

Kinematic layout (zero pose = arm pointing straight up, "candle"):
  J1  base yaw        axis z   at height h_j1 above table
  J2  shoulder pitch  axis y   at height d1 above table (offset d1-h_j1 above J1)
  J3  elbow pitch     axis y   a2 above J2 along link
  J4  forearm roll    axis z   l_34 above J3
  J5  wrist pitch     axis y   wrist centre, a3 above J3
  J6  tool roll       axis z   l_56 above J5
  TCP                 d6 above J5 (grasp point between finger pads)
J4/J5/J6 axes intersect at the wrist centre (spherical wrist) -> closed-form IK.

All units SI (m, kg, s) unless noted.
"""
import numpy as np
import copy

# ----------------------------------------------------------------------------
# Actuator catalogue (manufacturer data, 12 V variants)
# ----------------------------------------------------------------------------
ACTUATORS = {
    "STS3215_C018": dict(stall=2.94, rated=0.98, noload_speed=np.deg2rad(60)/0.222,
                         mass=0.055, dims=(0.0452, 0.0247, 0.035), backlash_deg=0.5,
                         res_deg=360/4096, stall_A=2.7, note="12V 30kg.cm, 1:345"),
    "STS3250":      dict(stall=4.90, rated=1.57, noload_speed=np.deg2rad(60)/0.133,
                         mass=0.0745, dims=(0.04522, 0.02472, 0.035), backlash_deg=0.5,
                         res_deg=360/4096, stall_A=4.2, note="12V 50kg.cm, steel gears"),
    "XL430_W250":   dict(stall=1.50, rated=None, noload_speed=61*2*np.pi/60,
                         mass=0.0572, dims=(0.0285, 0.0465, 0.034), backlash_deg=0.25,
                         res_deg=360/4096, stall_A=1.4, note="Dynamixel, 12V"),
}
HORN_SCREWS = 0.008  # kg per servo for horn + screws

# ----------------------------------------------------------------------------
# Baseline geometry (chosen in the trade study, see phase1_physics_design.md, section 3)
# ----------------------------------------------------------------------------
BASE = dict(
    h_j1=0.060,   # J1 output plane above table
    d1=0.110,     # J2 axis above table
    a2=0.160,     # J2 -> J3 (upper arm)
    a3=0.150,     # J3 -> J5 wrist centre (forearm)
    l_34=0.075,   # J3 -> J4 roll servo output (location only; no kinematic effect)
    l_56=0.040,   # J5 -> J6 flange
    d6=0.100,     # J5 -> TCP
    payload=0.200,
    gripper_mass=0.075,   # gripper body + fingers + pads (excl. servo)
    camera_mass=0.015,    # wrist camera module + bracket
    j2_reduction=2.0,     # external reduction on shoulder (timing belt)
    j2_motor="STS3250",
    j3_motor="STS3250",
    j1_motor="STS3215_C018",
    wrist_motor="STS3215_C018",   # J4, J5, J6
    grip_motor="STS3215_C018",
    rho=1270.0,           # PETG density, kg/m^3
    struct_margin=1.15,   # +15% for fasteners, bearings, cables
)

LIMITS = {  # (lower, upper) rad ; zero = candle pose
    "j1": (np.deg2rad(-170), np.deg2rad(170)),
    "j2": (np.deg2rad(-100), np.deg2rad(100)),
    "j3": (np.deg2rad(-110), np.deg2rad(135)),  # Phase 2 M2 elbow clearance study (l_34=75)
    "j4": (np.deg2rad(-170), np.deg2rad(170)),
    "j5": (np.deg2rad(-110), np.deg2rad(110)),  # as-built (Phase 2)
    "j6": (np.deg2rad(-170), np.deg2rad(170)),
}
VMAX = np.array([2.0, 2.0, 2.0, 3.0, 3.0, 3.0])     # rad/s design motion limits
AMAX = np.array([5.0, 5.0, 5.0, 10.0, 10.0, 10.0])  # rad/s^2


# ----------------------------------------------------------------------------
# Mass model: each link = list of (name, mass, com_xyz_in_link_frame, box_dims)
# ----------------------------------------------------------------------------
def box_shell_mass(L, w, h, t, rho):
    """Mass of a thin-walled rectangular tube of length L, outer w x h, wall t."""
    area = w * h - (w - 2 * t) * (h - 2 * t)
    return area * L * rho


def servo(name, motor, xyz):
    a = ACTUATORS[motor]
    return (name, a["mass"] + HORN_SCREWS, np.array(xyz), a["dims"])


def build_mass_model(p):
    m = p["struct_margin"]
    rho = p["rho"]
    links = {}
    # link1 turret: J2 motor housing(s) + bracket. (J1 motor housing is on base.)
    links["link1"] = [
        servo("J2_motor", p["j2_motor"], [0.0, -0.035, p["d1"] - p["h_j1"] - 0.03]),
        ("turret_struct", 0.090 * m, np.array([0, 0, 0.025]), (0.08, 0.08, 0.05)),
        ("j2_belt_pulleys", 0.030, np.array([0, -0.02, p["d1"] - p["h_j1"] - 0.015]), (0.04, 0.02, 0.05)),
    ]
    # link2 upper arm: tube 40x30 mm, 2.4 mm wall + end bosses; J3 motor housing at elbow
    ua = box_shell_mass(p["a2"], 0.040, 0.030, 0.0024, rho) + 0.020
    links["link2"] = [
        ("upper_arm_struct", ua * m, np.array([0, 0, p["a2"] / 2]), (0.03, 0.04, p["a2"])),
        servo("J3_motor", p["j3_motor"], [0.0, 0.0, p["a2"] - 0.01]),
    ]
    # link3 forearm proximal: elbow bracket + J4 motor housing
    links["link3"] = [
        ("elbow_bracket", 0.030 * m, np.array([0, 0, 0.02]), (0.03, 0.04, 0.04)),
        servo("J4_motor", p["wrist_motor"], [0.0, 0.0, p["l_34"] - 0.02]),
    ]
    # link4 forearm distal (rolls with J4): tube 32x26, 2.0 wall; J5 motor housing at wrist
    fl = p["a3"] - p["l_34"]
    fa = box_shell_mass(fl, 0.032, 0.026, 0.002, rho) + 0.012
    links["link4"] = [
        ("forearm_struct", fa * m, np.array([0, 0, fl / 2]), (0.026, 0.032, fl)),
        servo("J5_motor", p["wrist_motor"], [0.0, 0.0, fl - 0.005]),
    ]
    # link5 wrist bracket + J6 motor housing
    links["link5"] = [
        ("wrist_bracket", 0.020 * m, np.array([0, 0, 0.015]), (0.03, 0.03, 0.03)),
        servo("J6_motor", p["wrist_motor"], [0.0, 0.0, p["l_56"] - 0.02]),
    ]
    # link6 flange + gripper (with its servo) + wrist camera
    g_len = p["d6"] - p["l_56"]
    links["link6"] = [
        ("gripper_body", p["gripper_mass"] * m, np.array([0, 0, 0.45 * g_len]), (0.05, 0.04, g_len)),
        servo("grip_motor", p["grip_motor"], [0.0, 0.0, 0.025]),
        ("wrist_camera", p["camera_mass"], np.array([0.035, 0, 0.02]), (0.03, 0.03, 0.02)),
    ]
    return links


def box_inertia(mass, dims):
    x, y, z = dims
    return mass / 12.0 * np.diag([y * y + z * z, x * x + z * z, x * x + y * y])


def lump(components):
    M = sum(c[1] for c in components)
    com = sum(c[1] * c[2] for c in components) / M
    I = np.zeros((3, 3))
    for _, mi, ci, d in components:
        r = ci - com
        I += box_inertia(mi, d) + mi * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    return M, com, I


# ----------------------------------------------------------------------------
# URDF generation (primitive geometry, reference only)
# ----------------------------------------------------------------------------
def make_urdf(p, payload=None, name="arm6_ref"):
    links = build_mass_model(p)
    if payload is not None:
        links = copy.deepcopy(links)
        links["link6"].append(("payload", payload, np.array([0, 0, p["d6"] - p["l_56"]]), (0.03, 0.03, 0.03)))
    joints = [  # name, parent, child, xyz, axis
        ("j1", "base_link", "link1", (0, 0, p["h_j1"]), (0, 0, 1)),
        ("j2", "link1", "link2", (0, 0, p["d1"] - p["h_j1"]), (0, 1, 0)),
        ("j3", "link2", "link3", (0, 0, p["a2"]), (0, 1, 0)),
        ("j4", "link3", "link4", (0, 0, p["l_34"]), (0, 0, 1)),
        ("j5", "link4", "link5", (0, 0, p["a3"] - p["l_34"]), (0, 1, 0)),
        ("j6", "link5", "link6", (0, 0, p["l_56"]), (0, 0, 1)),
    ]
    eff = {
        "j1": ACTUATORS[p["j1_motor"]]["stall"],
        "j2": ACTUATORS[p["j2_motor"]]["stall"] * p["j2_reduction"] * 0.9,  # 90% belt efficiency
        "j3": ACTUATORS[p["j3_motor"]]["stall"],
        "j4": ACTUATORS[p["wrist_motor"]]["stall"],
        "j5": ACTUATORS[p["wrist_motor"]]["stall"],
        "j6": ACTUATORS[p["wrist_motor"]]["stall"],
    }
    out = [f'<?xml version="1.0"?>\n<robot name="{name}">']
    out.append('  <material name="grey"><color rgba="0.6 0.6 0.65 1"/></material>')
    out.append('  <link name="world"/>')
    out.append('  <joint name="world_fixed" type="fixed"><parent link="world"/><child link="base_link"/>'
               '<origin xyz="0 0 0"/></joint>')
    # base link
    out.append('  <link name="base_link">\n    <inertial><origin xyz="0 0 0.03"/><mass value="0.6"/>'
               '<inertia ixx="0.001" iyy="0.001" izz="0.0015" ixy="0" ixz="0" iyz="0"/></inertial>\n'
               f'    <visual><origin xyz="0 0 {p["h_j1"]/2}"/><geometry><cylinder radius="0.06" length="{p["h_j1"]}"/></geometry>'
               '<material name="grey"/></visual>\n  </link>')
    vis = {
        "link1": f'<origin xyz="0 0 {(p["d1"]-p["h_j1"])/2}"/><geometry><box size="0.07 0.07 {p["d1"]-p["h_j1"]}"/></geometry>',
        "link2": f'<origin xyz="0 0 {p["a2"]/2}"/><geometry><box size="0.03 0.04 {p["a2"]}"/></geometry>',
        "link3": f'<origin xyz="0 0 {p["l_34"]/2}"/><geometry><box size="0.03 0.04 {p["l_34"]}"/></geometry>',
        "link4": f'<origin xyz="0 0 {(p["a3"]-p["l_34"])/2}"/><geometry><box size="0.026 0.032 {p["a3"]-p["l_34"]}"/></geometry>',
        "link5": f'<origin xyz="0 0 {p["l_56"]/2}"/><geometry><box size="0.03 0.03 {p["l_56"]}"/></geometry>',
        "link6": f'<origin xyz="0 0 {(p["d6"]-p["l_56"])/2}"/><geometry><box size="0.05 0.04 {p["d6"]-p["l_56"]}"/></geometry>',
    }
    for ln, comps in links.items():
        M, com, I = lump(comps)
        out.append(f'  <link name="{ln}">\n    <inertial><origin xyz="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}"/>'
                   f'<mass value="{M:.4f}"/>'
                   f'<inertia ixx="{I[0,0]:.3e}" iyy="{I[1,1]:.3e}" izz="{I[2,2]:.3e}" '
                   f'ixy="{I[0,1]:.3e}" ixz="{I[0,2]:.3e}" iyz="{I[1,2]:.3e}"/></inertial>\n'
                   f'    <visual>{vis[ln]}<material name="grey"/></visual>\n'
                   f'    <collision>{vis[ln]}</collision>\n  </link>')
    for jn, par, ch, xyz, ax in joints:
        lo, hi = LIMITS[jn]
        idx = int(jn[1]) - 1
        out.append(f'  <joint name="{jn}" type="revolute"><parent link="{par}"/><child link="{ch}"/>'
                   f'<origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}"/><axis xyz="{ax[0]} {ax[1]} {ax[2]}"/>'
                   f'<limit lower="{lo:.4f}" upper="{hi:.4f}" effort="{eff[jn]:.2f}" velocity="{VMAX[idx]}"/></joint>')
    # TCP frame
    out.append('  <link name="tcp"/>')
    out.append(f'  <joint name="tcp_fixed" type="fixed"><parent link="link6"/><child link="tcp"/>'
               f'<origin xyz="0 0 {p["d6"]-p["l_56"]}"/></joint>')
    out.append('</robot>\n')
    return "\n".join(out)


# ----------------------------------------------------------------------------
# Kinematics
# ----------------------------------------------------------------------------
def Rz(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def Ry(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def fk(q, p):
    """Return TCP position and rotation."""
    R = Rz(q[0])
    pos = np.array([0, 0, p["d1"]])
    R = R @ Ry(q[1]); pos = pos + R @ np.array([0, 0, p["a2"]])
    R = R @ Ry(q[2]); pos = pos + R @ np.array([0, 0, p["a3"]])   # wrist centre
    R = R @ Rz(q[3]) @ Ry(q[4]) @ Rz(q[5])
    pos = pos + R @ np.array([0, 0, p["d6"]])
    return pos, R


def ik(pos, R, p, elbow_up=True):
    """Closed-form IK. Returns q (6,) or None if unreachable."""
    pw = pos - p["d6"] * R[:, 2]
    q1 = np.arctan2(pw[1], pw[0])
    r = np.hypot(pw[0], pw[1])
    s = pw[2] - p["d1"]
    a2, a3 = p["a2"], p["a3"]
    D = (r * r + s * s - a2 * a2 - a3 * a3) / (2 * a2 * a3)
    if abs(D) > 1:
        return None
    q3 = np.arccos(D) * (1 if elbow_up else -1)
    q2 = np.arctan2(r, s) - np.arctan2(a3 * np.sin(q3), a2 + a3 * np.cos(q3))
    R03 = Rz(q1) @ Ry(q2 + q3)
    R36 = R03.T @ R
    q5 = np.arctan2(np.hypot(R36[0, 2], R36[1, 2]), R36[2, 2])
    if abs(np.sin(q5)) < 1e-6:
        q4 = 0.0
        q6 = np.arctan2(R36[1, 0], R36[0, 0])
    else:
        q4 = np.arctan2(R36[1, 2], R36[0, 2])
        q6 = np.arctan2(R36[2, 1], -R36[2, 0])
    q = np.array([q1, q2, q3, q4, q5, q6])
    return q


def within_limits(q):
    for i, k in enumerate(["j1", "j2", "j3", "j4", "j5", "j6"]):
        lo, hi = LIMITS[k]
        if q[i] < lo - 1e-9 or q[i] > hi + 1e-9:
            return False
    return True


def tool_rot_from_pitch(phi, yaw=0.0):
    """Tool orientation in the arm plane: approach vector z_t at pitch phi from straight
    down (phi=0 -> pointing down, phi=+90deg -> pointing horizontally outward)."""
    # Start pointing down: z_t = (0,0,-1). Rotate about y by +phi tilts z_t towards +x.
    R_down = np.array([[-1, 0, 0], [0, 1, 0], [0, 0, -1]])  # Ry(pi)
    return Rz(yaw) @ Ry(-phi) @ R_down
