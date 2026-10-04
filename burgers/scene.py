"""Programmatic lab-bench scene for Burgers (MjSpec), driven by :class:`SceneConfig`.

The scene is a tidy materials-science bench: laminate top, back wall with pegboard and
safety signs, overhead lighting and static decor (microscope, grinder/polisher, specimen
cabinet, label printer, desiccator, e-stop), all outside the arm's reach and collision-free
(``contype=conaffinity=0``). Functional, colliding objects:

* a 3D-printable specimen tray with per-type pockets (pedestal + lead-in rim + finger relief),
* an inspection fixture (stage) at about (0, +190) mm that accepts both specimen types,
* PASS / FAIL drop-in bins at about (0, -205) mm,
* specimens: metallographic mounts (Ø30 x 20 mm, 25 g) and steel coupons (20 x 20 x 5 mm, 16 g),
* a staging plate (out of reach) that holds specimens not used in an episode.

Pocket geometry (mm): the fingertips extend 20.9 past the TCP, and the TCP is at specimen
mid-height, so the relief floor must be at least 20.9 - h/2 + 3 below the seat:
mounts 13.9 (seat 16 above the floor), coupons 21.4 (seat 22 above the floor).

Phase 4 randomises the config (colours, lighting, poses) for domain randomisation.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from pathlib import Path

import mujoco
import numpy as np

from burgers import textures
from burgers.paths import LAB_XML, ROBOT_XML

MM = 1e-3
G = mujoco.mjtGeom

# palette (printed parts)
OFF_WHITE = (0.929, 0.929, 0.918, 1.0)   # #EDEDEA
GRAPHITE = (0.180, 0.192, 0.208, 1.0)    # #2E3135
ACCENT = (0.122, 0.435, 0.922, 1.0)      # #1F6FEB

SPECIMEN_DIMS: dict[str, dict[str, float]] = {
    "mount": dict(width=0.030, height=0.020, mass=0.025),    # cylinder Ø30 x 20, phenolic
    "coupon": dict(width=0.020, height=0.005, mass=0.016),   # 20 x 20 x 5 steel
}

# pocket design per kind (mm): floor -> seat (pedestal top), pedestal radius, rim inner radius,
# rim height above the seat, rim half-angle (deg) about the axis perpendicular to the grasp axis
POCKET = {
    "mount": dict(seat=16.0, ped_r=8.0, rim_r=23.5, rim_h=8.0, rim_half=40.0),
    "coupon": dict(seat=22.0, ped_r=5.0, rim_r=21.0, rim_h=6.0, rim_half=12.0),
    "fixture": dict(seat=22.0, ped_r=7.0, rim_r=24.0, rim_h=7.0, rim_half=45.0),
}
TRAY_FLOOR = 4.0      # mm, base plate thickness
CEILING_Z = 1.60      # m, room ceiling (light panels, top-camera mount)
CHAMFER = 3.0         # mm, lead-in


@dataclass
class SpecimenSpec:
    """One specimen: id, kind ('mount' | 'coupon'), body colour, ID-dot colour, ground-truth label."""

    sid: str
    kind: str
    rgba: tuple[float, float, float, float]
    dot_rgba: tuple[float, float, float, float]
    passed: bool = True

    @property
    def width(self) -> float:
        """Grasp width across the fingers (m)."""
        return SPECIMEN_DIMS[self.kind]["width"]

    @property
    def height(self) -> float:
        """Height (m)."""
        return SPECIMEN_DIMS[self.kind]["height"]


def default_specimens() -> list[SpecimenSpec]:
    """4 phenolic mounts (black, red, green, blue) + 4 steel coupons, with unique ID dots."""
    phenolic = [(0.06, 0.06, 0.06, 1), (0.62, 0.10, 0.08, 1), (0.10, 0.42, 0.18, 1), (0.10, 0.20, 0.55, 1)]
    dots = [(1, 1, 1, 1), (1, 0.85, 0.1, 1), (1, 0.5, 0.0, 1), (0.9, 0.2, 0.8, 1),
            (0.1, 0.85, 0.9, 1), (0.6, 0.95, 0.2, 1), (0.55, 0.3, 0.9, 1), (1.0, 0.55, 0.7, 1)]
    out = [SpecimenSpec(f"M{i + 1}", "mount", phenolic[i], dots[i], passed=(i % 2 == 0)) for i in range(4)]
    out += [SpecimenSpec(f"C{i + 1}", "coupon", (0.62, 0.63, 0.65, 1), dots[4 + i], passed=(i % 2 == 1))
            for i in range(4)]
    return out


@dataclass
class SceneConfig:
    """Everything that defines the lab scene. Phase 4 randomises these fields."""

    # functional layout (m, rad)
    tray_pos: tuple[float, float] = (0.200, 0.0)
    tray_yaw: float = 0.0
    tray_rows_x: tuple[float, ...] = (-0.075, -0.025, 0.025, 0.075)   # tray-local
    mount_col_y: float = 0.055
    coupon_col_y: float = -0.055
    fixture_pos: tuple[float, float] = (0.0, 0.190)
    fixture_yaw: float = 0.0                    # finger axis at the fixture (from world +Y)
    bin_pass_pos: tuple[float, float] = (0.052, -0.205)
    bin_fail_pos: tuple[float, float] = (-0.052, -0.205)
    bin_inner: float = 0.090
    bin_height: float = 0.050
    staging_pos: tuple[float, float] = (0.180, 0.520)
    specimens: list[SpecimenSpec] = field(default_factory=default_specimens)
    # look
    tray_rgba: tuple[float, ...] = ACCENT
    fixture_rgba: tuple[float, ...] = OFF_WHITE
    bench_rgba: tuple[float, ...] = (0.74, 0.77, 0.75, 1.0)       # light laminate
    wall_rgba: tuple[float, ...] = (0.90, 0.90, 0.87, 1.0)
    floor_rgb: tuple[tuple[float, float, float], tuple[float, float, float]] = ((0.55, 0.57, 0.58), (0.50, 0.52, 0.53))
    light_diffuse: float = 0.45
    ambient: float = 0.12
    decor: bool = True
    # cameras: name -> (pos, look-at target, fovy)
    cameras: dict[str, tuple[tuple[float, float, float], tuple[float, float, float], float]] = field(
        default_factory=lambda: {
            "front_cam": ((0.64, 0.0, 0.38), (0.08, 0.0, 0.03), 45.0),
            "top_cam": ((0.06, 0.0, 0.90), (0.06, 0.0, 0.0), 40.0),
        })


@dataclass
class Pocket:
    """A place target: seat centre (world, m), kind and finger-axis yaw of the relief slots."""

    name: str
    kind: str
    seat: np.ndarray
    slot_yaw: float


@dataclass
class SceneInfo:
    """Task-relevant metadata of a built scene."""

    pockets: list[Pocket]
    fixture: Pocket
    bins: dict[str, dict[str, np.ndarray | float]]
    staging: list[np.ndarray]
    specimens: list[SpecimenSpec]
    default_assignment: dict[str, str]          # specimen id -> pocket name

    def pocket(self, name: str) -> Pocket:
        """Pocket by name."""
        return next(p for p in self.pockets if p.name == name)

    def specimen(self, sid: str) -> SpecimenSpec:
        """Specimen by id."""
        return next(s for s in self.specimens if s.sid == sid)

    def reach_targets(self, approach: float = 0.080, drop_clear: float = 0.040,
                      jitter: dict[str, float] | None = None, yaw_range: dict[str, float] | None = None
                      ) -> list[tuple[str, np.ndarray, float]]:
        """Every top-down TCP target the sorting task uses: (label, position, finger-axis yaw).

        Tray pockets include the per-episode jitter corners (+-xy, +-yaw) for their kind;
        grasp = specimen mid-height, pre-grasp/lift = grasp + ``approach``; bins at the drop height.
        """
        jitter = jitter or {"mount": 0.005, "coupon": 0.0025}
        yaw_range = yaw_range or {"mount": 0.0, "coupon": math.radians(30)}
        out = []
        for pk in self.pockets:
            h = SPECIMEN_DIMS[pk.kind]["height"]
            j, yr = jitter[pk.kind], yaw_range[pk.kind]
            for dx in (-j, 0.0, j):
                for dy in (-j, 0.0, j):
                    for dyaw in sorted({-yr, 0.0, yr}):
                        g = pk.seat + np.array([dx, dy, h / 2])
                        out.append((f"{pk.name} grasp", g, pk.slot_yaw + dyaw))
                        out.append((f"{pk.name} pregrasp", g + np.array([0, 0, approach]), pk.slot_yaw + dyaw))
        for kind in ("mount", "coupon"):
            h = SPECIMEN_DIMS[kind]["height"]
            g = self.fixture.seat + np.array([0, 0, h / 2])
            out.append((f"fixture {kind} place", g, self.fixture.slot_yaw))
            out.append((f"fixture {kind} approach", g + np.array([0, 0, approach]), self.fixture.slot_yaw))
            for lbl, b in self.bins.items():
                for k, spot in enumerate(b["drops"]):
                    d = spot + np.array([0, 0, b["height"] + drop_clear + h / 2])
                    out.append((f"bin {lbl} drop{k} {kind}", d, 0.0))
        return out


# ----------------------------------------------------------------------------- helpers
def quat_from_mat(R: np.ndarray) -> np.ndarray:
    """Rotation matrix -> MuJoCo quaternion (w, x, y, z)."""
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


def quat_yaw(yaw: float) -> np.ndarray:
    """Quaternion of a rotation about world Z."""
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def look_at_quat(pos, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """Camera quaternion looking from ``pos`` to ``target`` (MuJoCo cameras look along -Z)."""
    f = np.asarray(target, float) - np.asarray(pos, float)
    f /= np.linalg.norm(f)
    u = np.asarray(up, float)
    if abs(f @ u) > 0.99:
        u = np.array([1.0, 0.0, 0.0])
    x = np.cross(f, u)
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    return quat_from_mat(np.column_stack([x, y, -f]))


def panel_quat(right, up) -> np.ndarray:
    """Quaternion for a flat panel whose local x = text right, y = text up, z = outward normal."""
    r, u = np.asarray(right, float), np.asarray(up, float)
    return quat_from_mat(np.column_stack([r, u, np.cross(r, u)]))


def _rgba(c) -> list[float]:
    return [float(v) for v in c]


class _Builder:
    """Thin convenience layer over MjSpec for primitive geoms."""

    def __init__(self, spec: mujoco.MjSpec):
        self.spec = spec
        self.n = 0

    def geom(self, body, gtype, size, pos=(0, 0, 0), quat=None, rgba=None, material=None,
             collide=False, name=None, **kw):
        self.n += 1
        g = body.add_geom(type=gtype, size=list(size) + [0] * (3 - len(size)), pos=list(pos))
        g.name = name or ""
        if quat is not None:
            g.quat = list(quat)
        if material:
            g.material = material
        if rgba is not None:
            g.rgba = _rgba(rgba)
        g.contype = 1 if collide else 0
        g.conaffinity = 1 if collide else 0
        g.group = kw.pop("group", 0 if collide else 1)
        if not collide:
            g.density = 0.0
        for k, v in kw.items():
            setattr(g, k, v)
        return g

    def box(self, body, half, pos, **kw):
        return self.geom(body, G.mjGEOM_BOX, half, pos, **kw)

    def cyl(self, body, r, half_h, pos, **kw):
        return self.geom(body, G.mjGEOM_CYLINDER, (r, half_h), pos, **kw)

    def capsule_fromto(self, body, a, b, r, **kw):
        g = self.geom(body, G.mjGEOM_CAPSULE, (r,), **kw)
        g.fromto = list(a) + list(b)
        return g

    def material(self, name, rgba=(1, 1, 1, 1), texture=None, **kw):
        m = self.spec.add_material(name=name)
        m.rgba = _rgba(rgba)
        if texture:
            tex = list(m.textures)
            tex[int(mujoco.mjtTextureRole.mjTEXROLE_RGB)] = texture
            m.textures = tex
        for k, v in kw.items():
            setattr(m, k, v)
        return name

    def texture(self, name, path: Path):
        t = self.spec.add_texture(name=name, type=mujoco.mjtTexture.mjTEXTURE_2D)
        t.file = str(path.relative_to(ROBOT_XML.parent)).replace("\\", "/")
        return name


# ----------------------------------------------------------------------------- pockets
def _pocket_geoms(b: _Builder, body, centre_mm, kind: str, floor_mm: float, rgba, slot_yaw_local: float,
                  prefix: str) -> None:
    """Pedestal + chamfered rim arcs (only perpendicular to the grasp axis) for one pocket.

    ``centre_mm`` is the pocket centre in the body frame (mm); geometry from ``POCKET[kind]``.
    The rim sits in two arcs of +-rim_half about the axis perpendicular to the fingers, so the
    finger-relief slots (both sides, along the grasp axis) reach down to the floor.
    """
    P = POCKET[kind]
    cx, cy = centre_mm
    seat = floor_mm + P["seat"]
    top = seat + P["rim_h"]
    b.cyl(body, P["ped_r"] * MM, (seat - floor_mm) / 2 * MM, (cx * MM, cy * MM, (floor_mm + seat) / 2 * MM),
          rgba=rgba, collide=True, name=f"{prefix}_ped")
    r_in, thick = P["rim_r"], 6.0
    seg = 10.0 if P["rim_half"] > 20 else 8.0
    n_seg = max(1, int(round(2 * P["rim_half"] / seg)))
    perp = slot_yaw_local                         # finger axis is +Y rotated by slot_yaw -> perp axis is +X rotated
    for side in (0.0, math.pi):
        for k in range(n_seg):
            a = perp + side + math.radians(-P["rim_half"] + (k + 0.5) * 2 * P["rim_half"] / n_seg)
            c, s = math.cos(a), math.sin(a)
            tang = (r_in + thick / 2) * math.tan(math.radians(P["rim_half"] / n_seg)) + 0.3
            q = quat_yaw(a)
            # lower ring (full thickness) up to top - chamfer
            rm = r_in + thick / 2
            h0, h1 = floor_mm, top - CHAMFER
            b.box(body, (thick / 2 * MM, tang * MM, (h1 - h0) / 2 * MM),
                  ((cx + rm * c) * MM, (cy + rm * s) * MM, (h0 + h1) / 2 * MM), quat=q, rgba=rgba, collide=True)
            # upper ring (outer half) to the top
            ro = r_in + CHAMFER + (thick - CHAMFER) / 2
            b.box(body, ((thick - CHAMFER) / 2 * MM, tang * MM, CHAMFER / 2 * MM),
                  ((cx + ro * c) * MM, (cy + ro * s) * MM, (top - CHAMFER / 2) * MM), quat=q, rgba=rgba, collide=True)
            # 45 deg lead-in chamfer between (r_in, top-CHAMFER) and (r_in+CHAMFER, top)
            rc = r_in + CHAMFER / 2 + 0.35
            qc = np.zeros(4)
            mujoco.mju_mulQuat(qc, q, np.array([math.cos(-math.pi / 8), 0, math.sin(-math.pi / 8), 0]))
            b.box(body, (CHAMFER * 0.7071 * MM, tang * MM, 0.5 * MM),
                  ((cx + rc * c) * MM, (cy + rc * s) * MM, (top - CHAMFER / 2 - 0.35) * MM),
                  quat=qc, rgba=rgba, collide=True)


# ----------------------------------------------------------------------------- objects
def _add_tray(b: _Builder, cfg: SceneConfig) -> list[Pocket]:
    world = b.spec.worldbody
    tray = world.add_body(name="tray", pos=[cfg.tray_pos[0], cfg.tray_pos[1], 0.0], quat=list(quat_yaw(cfg.tray_yaw)))
    hx, hy = 0.105, 0.095
    b.box(tray, (hx, hy, TRAY_FLOOR / 2 * MM), (0, 0, TRAY_FLOOR / 2 * MM), rgba=cfg.tray_rgba, collide=True,
          name="tray_base")
    wall_h = 10.0
    for sx in (-1, 1):
        b.box(tray, (1.5 * MM, hy, wall_h / 2 * MM), (sx * (hx - 1.5 * MM), 0, wall_h / 2 * MM),
              rgba=cfg.tray_rgba, collide=True)
    for sy in (-1, 1):
        b.box(tray, (hx, 1.5 * MM, wall_h / 2 * MM), (0, sy * (hy - 1.5 * MM), wall_h / 2 * MM),
              rgba=cfg.tray_rgba, collide=True)
    # column dividers: printed label strip between the columns
    b.box(tray, (hx - 4 * MM, 6 * MM, 0.4 * MM), (0, 0, (TRAY_FLOOR + 0.4) * MM), material="m_lbl_tray")
    pockets = []
    R = np.array([[math.cos(cfg.tray_yaw), -math.sin(cfg.tray_yaw)], [math.sin(cfg.tray_yaw), math.cos(cfg.tray_yaw)]])
    for kind, col_y in (("mount", cfg.mount_col_y), ("coupon", cfg.coupon_col_y)):
        for i, x in enumerate(cfg.tray_rows_x):
            name = f"tray_{kind[0]}{i + 1}"
            _pocket_geoms(b, tray, (x / MM, col_y / MM), kind, TRAY_FLOOR, OFF_WHITE if kind == "mount" else
                          (0.80, 0.82, 0.86, 1), 0.0, name)
            xy = np.array(cfg.tray_pos) + R @ np.array([x, col_y])
            seat = (TRAY_FLOOR + POCKET[kind]["seat"]) * MM
            pockets.append(Pocket(name, kind, np.array([xy[0], xy[1], seat]), cfg.tray_yaw))
    return pockets


def _add_fixture(b: _Builder, cfg: SceneConfig) -> Pocket:
    world = b.spec.worldbody
    fx = world.add_body(name="fixture", pos=[cfg.fixture_pos[0], cfg.fixture_pos[1], 0.0],
                        quat=list(quat_yaw(cfg.fixture_yaw)))
    plinth_h = 30.0
    b.box(fx, (0.040, 0.040, plinth_h / 2 * MM), (0, 0, plinth_h / 2 * MM), rgba=GRAPHITE, collide=True,
          name="fixture_plinth")
    floor = plinth_h + 6.0
    b.box(fx, (0.045, 0.045, 3 * MM), (0, 0, (plinth_h + 3) * MM), rgba=ACCENT, collide=True, name="fixture_stage")
    _pocket_geoms(b, fx, (0.0, 0.0), "fixture", floor, cfg.fixture_rgba, 0.0, "fixture")
    # INSPECT label on the outward (+X) face of the plinth, and a graduated scale strip
    b.box(fx, (0.034, 0.010, 0.4 * MM), (0.0, -0.034, (plinth_h + 6.4) * MM), material="m_lbl_inspect")
    seat = (floor + POCKET["fixture"]["seat"]) * MM
    return Pocket("fixture", "fixture", np.array([cfg.fixture_pos[0], cfg.fixture_pos[1], seat]), cfg.fixture_yaw)


def _add_bin(b: _Builder, cfg: SceneConfig, label: str, xy, rim_rgba, body_rgba) -> dict:
    world = b.spec.worldbody
    body = world.add_body(name=f"bin_{label.lower()}", pos=[xy[0], xy[1], 0.0])
    t, h, w = 3 * MM, cfg.bin_height, cfg.bin_inner / 2
    # floor: 3 mm visible, collision box extended 20 mm down into the bench so thin coupons
    # dropped into the bin cannot tunnel through it
    b.box(body, (w + t, w + t, (t + 0.020) / 2), (0, 0, (t - 0.020) / 2), rgba=body_rgba, collide=True,
          name=f"bin_{label.lower()}_floor")
    for sx in (-1, 1):
        b.box(body, (t / 2, w + t, h / 2), (sx * (w + t / 2), 0, h / 2), rgba=body_rgba, collide=True)
        b.box(body, (w + t, t / 2, h / 2), (0, sx * (w + t / 2), h / 2), rgba=body_rgba, collide=True)
        # coloured rim caps
        b.box(body, (t / 2 + 0.3 * MM, w + t, 1.5 * MM), (sx * (w + t / 2), 0, h + 1.5 * MM), rgba=rim_rgba)
        b.box(body, (w + t, t / 2 + 0.3 * MM, 1.5 * MM), (0, sx * (w + t / 2), h + 1.5 * MM), rgba=rim_rgba)
    b.box(body, (w * 0.9, w * 0.34, 0.3 * MM), (0, 0, t + 0.3 * MM), material=f"m_lbl_{label.lower()}",
          quat=list(quat_yaw(math.pi / 2)))
    q = 0.021      # quadrant drop spots: 2x2 grid fits four Ø30 mounts side by side
    drops = [np.array([xy[0] + sx * q, xy[1] + sy * q, 0.0]) for sx in (1, -1) for sy in (1, -1)]
    return dict(centre=np.array([xy[0], xy[1], 0.0]), half=w, height=h, floor=t, drops=drops)


def _add_specimens(b: _Builder, cfg: SceneConfig, poses: dict[str, np.ndarray]) -> None:
    world = b.spec.worldbody
    for sp in cfg.specimens:
        d = SPECIMEN_DIMS[sp.kind]
        body = world.add_body(name=f"spec_{sp.sid}", pos=list(poses[sp.sid]))
        body.add_freejoint(name=f"spec_{sp.sid}_jnt")
        h = d["height"]
        if sp.kind == "mount":
            g = b.cyl(body, d["width"] / 2, h / 2, (0, 0, 0), rgba=sp.rgba, collide=True, name=f"spec_{sp.sid}",
                      group=0)
            b.cyl(body, 0.009, 0.2 * MM, (0, 0, h / 2 + 0.1 * MM), rgba=(0.78, 0.80, 0.83, 1), material="m_polished")
            b.cyl(body, 0.0025, 0.25 * MM, (0.0115, 0, h / 2 + 0.1 * MM), rgba=sp.dot_rgba)
        else:
            g = b.box(body, (d["width"] / 2, d["width"] / 2, h / 2), (0, 0, 0), rgba=sp.rgba, collide=True,
                      name=f"spec_{sp.sid}", group=0, material="m_steel")
            b.cyl(body, 0.0025, 0.2 * MM, (0.0055, 0.0055, h / 2 + 0.05 * MM), rgba=sp.dot_rgba)
        g.mass = d["mass"]
        g.friction = [0.6, 0.01, 0.001]
        g.condim = 4
        g.solref = [0.004, 1.0]


def _add_room(b: _Builder, cfg: SceneConfig) -> None:
    """Bench, wall, floor, lights; all collision-free except the bench top."""
    s, world = b.spec, b.spec.worldbody
    b.box(world, (0.485, 1.0, 0.015), (-0.065, 0.0, -0.015), rgba=cfg.bench_rgba, collide=True, name="bench_top",
          material="m_bench")
    # edge banding + under-bench cabinets and legs (graphite)
    b.box(world, (0.004, 1.0, 0.016), (0.424, 0.0, -0.016), rgba=GRAPHITE)
    b.box(world, (0.45, 0.98, 0.40), (-0.08, 0.0, -0.46), rgba=(0.33, 0.35, 0.37, 1))
    for y in (-0.66, -0.33, 0.0, 0.33, 0.66):
        b.box(world, (0.002, 0.15, 0.36), (0.372, y, -0.46), rgba=(0.42, 0.44, 0.46, 1))
        b.box(world, (0.006, 0.05, 0.006), (0.378, y, -0.14), rgba=(0.75, 0.75, 0.75, 1))
    b.box(world, (0.45, 0.98, 0.03), (-0.08, 0.0, -0.885), rgba=(0.12, 0.12, 0.13, 1))
    # floor and wall
    b.geom(world, G.mjGEOM_PLANE, (3, 3, 0.05), (0, 0, -0.9), material="m_floor", name="floor")
    b.box(world, (0.01, 2.0, 1.25), (-0.56, 0.0, 0.35), rgba=cfg.wall_rgba, name="wall")
    for side in (-1, 1):                                                   # side walls
        b.box(world, (1.5, 0.01, 1.25), (0.9, side * 1.4, 0.35), rgba=cfg.wall_rgba)
    b.box(world, (1.5, 1.41, 0.01), (0.9, 0.0, CEILING_Z + 0.01), rgba=(0.95, 0.95, 0.93, 1))   # ceiling
    b.box(world, (0.004, 1.0, 0.05), (-0.548, 0.0, 0.05), rgba=(0.80, 0.81, 0.79, 1))   # backsplash
    # ceiling light panels (emissive)
    for y in (-0.45, 0.45):
        b.box(world, (0.30, 0.08, 0.008), (0.05, y, CEILING_Z - 0.008), material="m_lightpanel")
    lights = [((0.35, 0.45, 1.5), (-0.25, -0.45, -1.5), True, cfg.light_diffuse),
              ((0.35, -0.45, 1.5), (-0.25, 0.45, -1.5), False, 0.6 * cfg.light_diffuse),
              ((-0.3, 0.0, 1.4), (0.4, 0.0, -1.4), False, 0.35 * cfg.light_diffuse)]
    for i, (pos, d, shadow, dif) in enumerate(lights):
        lt = world.add_light(name=f"ceiling_{i}", pos=list(pos), dir=list(d))
        lt.castshadow = shadow
        lt.diffuse = [dif, dif, dif * 0.97]
        lt.specular = [0.15, 0.15, 0.15]
        lt.cutoff = 70
        lt.exponent = 2


def _add_decor(b: _Builder, cfg: SceneConfig) -> None:
    """Static lab decor kept outside the arm's reach (> 0.45 m) and out of the camera views."""
    w = b.spec.worldbody
    # --- wall: banner, signs, pegboard with tools, shelf with reagent bottles
    nrm = np.array([1.0, 0, 0])
    q_wall = panel_quat((0, 1, 0), (0, 0, 1))
    b.box(w, (0.45, 0.042, 0.002), (-0.548, 0.0, 0.86), quat=q_wall, material="m_banner")
    b.box(w, (0.075, 0.10, 0.002), (-0.548, -0.16, 0.47), quat=q_wall, material="m_sign_robot")
    b.box(w, (0.075, 0.10, 0.002), (-0.548, -0.34, 0.47), quat=q_wall, material="m_sign_eyes")
    b.box(w, (0.30, 0.25, 0.004), (-0.546, 0.30, 0.47), quat=q_wall, material="m_pegboard")
    for i, (y, ln, col) in enumerate([(0.10, 0.14, (0.75, 0.76, 0.78, 1)), (0.16, 0.10, (0.9, 0.3, 0.1, 1)),
                                      (0.22, 0.16, (0.2, 0.2, 0.22, 1)), (0.30, 0.12, ACCENT),
                                      (0.40, 0.18, (0.75, 0.76, 0.78, 1)), (0.48, 0.08, (0.9, 0.75, 0.1, 1))]):
        b.capsule_fromto(w, (-0.540, y, 0.62), (-0.540, y, 0.62 - ln), 0.004 + 0.002 * (i % 2), rgba=col)
    b.box(w, (0.012, 0.06, 0.002), (-0.538, 0.40, 0.36), rgba=(0.75, 0.76, 0.78, 1))     # caliper-ish
    b.box(w, (0.09, 0.30, 0.006), (-0.47, -0.55, 0.70), rgba=OFF_WHITE)                    # shelf
    for i, y in enumerate(np.linspace(-0.78, -0.32, 6)):
        col = [(0.55, 0.30, 0.08, 0.9), (0.85, 0.88, 0.9, 0.6), (0.2, 0.35, 0.7, 0.9)][i % 3]
        b.cyl(w, 0.025, 0.05 + 0.01 * (i % 2), (-0.47, y, 0.756 + 0.01 * (i % 2)), rgba=col)
        b.cyl(w, 0.012, 0.012, (-0.47, y, 0.82 + 0.02 * (i % 2)), rgba=GRAPHITE)
    # --- optical microscope (metallurgical, inverted-style) at (-0.30, 0.62)
    mx, my = -0.30, 0.62
    b.box(w, (0.11, 0.09, 0.02), (mx, my, 0.02), rgba=OFF_WHITE)
    b.box(w, (0.035, 0.05, 0.14), (mx - 0.06, my, 0.18), rgba=OFF_WHITE)
    b.box(w, (0.09, 0.06, 0.03), (mx, my, 0.33), rgba=OFF_WHITE)
    b.box(w, (0.07, 0.08, 0.008), (mx + 0.03, my, 0.15), rgba=GRAPHITE)                     # stage
    b.cyl(w, 0.022, 0.03, (mx + 0.03, my, 0.27), rgba=GRAPHITE)                            # turret
    for dy in (-0.02, 0.0, 0.02):
        b.cyl(w, 0.006, 0.02, (mx + 0.03 + dy * 0.5, my + dy, 0.22), rgba=(0.75, 0.76, 0.78, 1))
    for dy in (-0.018, 0.018):
        b.capsule_fromto(w, (mx + 0.05, my + dy, 0.36), (mx + 0.11, my + dy, 0.42), 0.009, rgba=GRAPHITE)
    b.cyl(w, 0.03, 0.012, (mx - 0.02, my + 0.065, 0.10), rgba=GRAPHITE, quat=[0.7071, 0.7071, 0, 0])   # focus knob
    b.cyl(w, 0.03, 0.012, (mx - 0.02, my - 0.065, 0.10), rgba=GRAPHITE, quat=[0.7071, 0.7071, 0, 0])
    b.box(w, (0.004, 0.03, 0.01), (mx + 0.112, my, 0.03), rgba=ACCENT)                      # power switch
    # --- grinder / polisher at (-0.16, -0.66)
    px, py = -0.16, -0.66
    b.box(w, (0.17, 0.16, 0.07), (px, py, 0.07), rgba=GRAPHITE)
    b.cyl(w, 0.125, 0.025, (px, py, 0.165), rgba=(0.45, 0.47, 0.49, 1))                    # splash bowl
    b.cyl(w, 0.112, 0.026, (px, py, 0.168), rgba=(0.22, 0.24, 0.26, 1))
    b.cyl(w, 0.100, 0.003, (px, py, 0.197), rgba=(0.20, 0.32, 0.62, 1))                     # polishing cloth
    b.capsule_fromto(w, (px - 0.14, py + 0.08, 0.14), (px - 0.14, py + 0.08, 0.26), 0.008, rgba=(0.75, 0.76, 0.78, 1))
    b.capsule_fromto(w, (px - 0.14, py + 0.08, 0.26), (px - 0.03, py + 0.03, 0.24), 0.006, rgba=(0.75, 0.76, 0.78, 1))
    b.box(w, (0.03, 0.10, 0.03), (px + 0.17, py, 0.06), rgba=OFF_WHITE,
          quat=list(quat_from_mat(np.array([[0.8, 0, 0.6], [0, 1, 0], [-0.6, 0, 0.8]]))))     # control panel
    for i, col in enumerate([(0.1, 0.8, 0.2, 1), (0.9, 0.15, 0.1, 1), ACCENT]):
        b.cyl(w, 0.008, 0.004, (px + 0.19, py - 0.05 + 0.05 * i, 0.08), rgba=col,
              quat=list(quat_from_mat(np.array([[0.8, 0, 0.6], [0, 1, 0], [-0.6, 0, 0.8]]))))
    # --- specimen cabinet (drawers facing +X) at (0.27, -0.72)
    cx, cy = 0.27, -0.72
    b.box(w, (0.11, 0.15, 0.12), (cx, cy, 0.12), rgba=GRAPHITE)
    for r in range(3):
        for c in range(2):
            z, y = 0.045 + 0.075 * r, cy - 0.072 + 0.144 * c
            b.box(w, (0.003, 0.068, 0.033), (cx + 0.111, y, z), rgba=OFF_WHITE)
            b.box(w, (0.004, 0.025, 0.004), (cx + 0.116, y, z + 0.012), rgba=ACCENT)
            b.box(w, (0.002, 0.03, 0.008), (cx + 0.114, y, z - 0.014), rgba=(0.98, 0.98, 0.95, 1))
    b.box(w, (0.09, 0.022, 0.001), (cx + 0.1115, cy, 0.265),
          quat=list(panel_quat((0, 1, 0), (0, 0, 1))), material="m_cabinet_lbl")
    b.box(w, (0.11, 0.15, 0.025), (cx, cy, 0.265), rgba=GRAPHITE)
    # --- label printer at (0.27, 0.62)
    lx, ly = 0.27, 0.62
    b.box(w, (0.07, 0.05, 0.04), (lx, ly, 0.04), rgba=GRAPHITE)
    b.box(w, (0.07, 0.05, 0.004), (lx, ly, 0.083), rgba=OFF_WHITE)
    b.box(w, (0.03, 0.012, 0.0004), (lx + 0.095, ly, 0.02), rgba=(1, 1, 1, 1))              # label tape
    b.cyl(w, 0.008, 0.003, (lx - 0.03, ly + 0.025, 0.088), rgba=ACCENT)
    # --- desiccator (glass) at (-0.02, 0.80)
    b.cyl(w, 0.10, 0.07, (-0.02, 0.80, 0.07), rgba=(0.75, 0.85, 0.9, 0.35))
    b.geom(w, G.mjGEOM_ELLIPSOID, (0.10, 0.10, 0.04), (-0.02, 0.80, 0.14), rgba=(0.75, 0.85, 0.9, 0.35))
    b.geom(w, G.mjGEOM_SPHERE, (0.015,), (-0.02, 0.80, 0.185), rgba=(0.75, 0.85, 0.9, 0.6))
    # --- e-stop at (0.34, 0.40)
    b.box(w, (0.035, 0.035, 0.03), (0.34, 0.40, 0.03), rgba=(0.98, 0.82, 0.10, 1))
    b.cyl(w, 0.022, 0.012, (0.34, 0.40, 0.072), rgba=(0.85, 0.08, 0.06, 1))
    # --- cable from base (graphite) to the back of the bench
    b.capsule_fromto(w, (-0.07, 0.0, 0.004), (-0.45, 0.10, 0.004), 0.004, rgba=GRAPHITE)
    _ = nrm


def _add_cameras(b: _Builder, cfg: SceneConfig) -> None:
    w = b.spec.worldbody
    for name, (pos, tgt, fovy) in cfg.cameras.items():
        up = (1.0, 0.0, 0.0) if name == "top_cam" else (0.0, 0.0, 1.0)
        cam = w.add_camera(name=name, pos=list(pos), quat=list(look_at_quat(pos, tgt, up)))
        cam.fovy = fovy
    if cfg.decor and "front_cam" in cfg.cameras:
        pos, tgt, _ = cfg.cameras["front_cam"]
        p, f = np.array(pos), np.array(tgt) - np.array(pos)
        f /= np.linalg.norm(f)
        body_c = p - 0.05 * f
        b.box(w, (0.03, 0.045, 0.03), tuple(body_c), quat=list(look_at_quat(pos, tgt)), rgba=GRAPHITE)
        head = body_c - np.array([0, 0, 0.05])
        b.capsule_fromto(w, tuple(body_c - np.array([0, 0, 0.02])), tuple(head), 0.008, rgba=GRAPHITE)
        for a in (0.0, 2.094, 4.189):
            foot = head + np.array([0.28 * math.cos(a), 0.28 * math.sin(a), 0.0])
            foot[2] = -0.9
            b.capsule_fromto(w, tuple(head), tuple(foot), 0.009, rgba=(0.25, 0.26, 0.28, 1))
    if cfg.decor and "top_cam" in cfg.cameras:
        pos, _, _ = cfg.cameras["top_cam"]
        # camera body hanging from the ceiling on a drop pole with a mounting plate
        b.box(w, (0.025, 0.025, 0.02), (pos[0], pos[1], pos[2] + 0.02), rgba=GRAPHITE)
        b.capsule_fromto(w, (pos[0], pos[1], pos[2] + 0.04), (pos[0], pos[1], CEILING_Z), 0.008, rgba=GRAPHITE)
        b.box(w, (0.05, 0.05, 0.004), (pos[0], pos[1], CEILING_Z - 0.004), rgba=GRAPHITE)


def _materials(b: _Builder, cfg: SceneConfig) -> None:
    tex = textures.make_all()
    for name, path in tex.items():
        b.texture(f"t_{name}", path)
        b.material(f"m_{name}", texture=f"t_{name}")
    ft = b.spec.add_texture(name="t_floor", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                            width=512, height=512)
    ft.rgb1, ft.rgb2 = list(cfg.floor_rgb[0]), list(cfg.floor_rgb[1])
    b.material("m_floor", texture="t_floor", texrepeat=[8, 8], texuniform=True, reflectance=0.05)
    b.material("m_bench", rgba=cfg.bench_rgba, reflectance=0.0, specular=0.25, shininess=0.3)
    b.material("m_lightpanel", rgba=(1, 1, 0.97, 1), emission=1.0)
    b.material("m_polished", rgba=(0.82, 0.84, 0.87, 1), reflectance=0.3, specular=0.9, shininess=0.9)
    b.material("m_steel", rgba=(0.62, 0.63, 0.65, 1), reflectance=0.15, specular=0.7, shininess=0.7)


def staging_positions(cfg: SceneConfig, n: int) -> list[np.ndarray]:
    """Slots on the out-of-reach staging plate (2 rows x 4), xy plus plate-top z."""
    out = []
    for i in range(n):
        r, c = divmod(i, 4)
        out.append(np.array([cfg.staging_pos[0] - 0.02 + 0.04 * r, cfg.staging_pos[1] - 0.06 + 0.04 * c, 0.004]))
    return out


# ----------------------------------------------------------------------------- build
def build_spec(cfg: SceneConfig | None = None, robot_xml: Path = ROBOT_XML) -> tuple[mujoco.MjSpec, SceneInfo]:
    """Build the lab scene around the robot model; returns the (uncompiled) spec and metadata."""
    cfg = cfg or SceneConfig()
    spec = mujoco.MjSpec.from_file(str(robot_xml))
    spec.modelname = "burgers_lab"
    for k in list(spec.keys):
        spec.delete(k)
    b = _Builder(spec)
    vis = spec.visual
    vis.headlight.ambient = [cfg.ambient] * 3
    vis.headlight.diffuse = [0.18] * 3
    vis.headlight.specular = [0.05] * 3
    vis.global_.offwidth, vis.global_.offheight = 1280, 960
    vis.global_.azimuth, vis.global_.elevation = 120, -28      # front-left: tripod out of the way
    vis.quality.shadowsize = 4096
    vis.map.znear = 0.005
    spec.stat.center = [0.12, 0.0, 0.15]
    spec.stat.extent = 0.8

    _materials(b, cfg)
    _add_room(b, cfg)
    pockets = _add_tray(b, cfg)
    fixture = _add_fixture(b, cfg)
    bins = {
        "PASS": _add_bin(b, cfg, "PASS", cfg.bin_pass_pos, (0.09, 0.65, 0.25, 1), OFF_WHITE),
        "FAIL": _add_bin(b, cfg, "FAIL", cfg.bin_fail_pos, (0.85, 0.15, 0.12, 1), GRAPHITE),
    }
    # staging plate (functional, out of reach) for specimens not used in an episode
    stage = spec.worldbody.add_body(name="staging", pos=[cfg.staging_pos[0], cfg.staging_pos[1], 0.0])
    b.box(stage, (0.05, 0.085, 0.002), (0, 0, 0.002), rgba=OFF_WHITE, collide=True, name="staging_plate")
    staging = staging_positions(cfg, len(cfg.specimens))

    # default assignment: specimens of each kind fill that kind's pockets in order
    assign, poses = {}, {}
    free = {k: [p for p in pockets if p.kind == k] for k in ("mount", "coupon")}
    for i, sp in enumerate(cfg.specimens):
        if free[sp.kind]:
            pk = free[sp.kind].pop(0)
            assign[sp.sid] = pk.name
            poses[sp.sid] = pk.seat + np.array([0, 0, sp.height / 2 + 0.0002])
        else:
            poses[sp.sid] = staging[i] + np.array([0, 0, sp.height / 2 + 0.0002])
    _add_specimens(b, cfg, poses)
    _add_cameras(b, cfg)
    if cfg.decor:
        _add_decor(b, cfg)

    info = SceneInfo(pockets, fixture, bins, staging, list(cfg.specimens), assign)
    return spec, info


def add_keyframes(spec: mujoco.MjSpec, model: mujoco.MjModel, arm_poses: dict[str, np.ndarray]) -> None:
    """Add keyframes with full-length qpos (arm pose + default specimen poses)."""
    for name, q in arm_poses.items():
        qpos = model.qpos0.copy()
        qpos[:6] = q
        qpos[6:8] = 0.0
        ctrl = np.zeros(model.nu)
        ctrl[:6] = q
        spec.add_key(name=name, qpos=qpos.tolist(), ctrl=ctrl.tolist())


def build_model(cfg: SceneConfig | None = None) -> tuple[mujoco.MjModel, SceneInfo, mujoco.MjSpec]:
    """Compile the scene (with home/rest keyframes); returns (model, info, spec)."""
    from burgers.params import load_params
    spec, info = build_spec(cfg)
    m0 = spec.compile()
    poses = load_params().poses
    add_keyframes(spec, m0, {"home": poses["home"], "rest": poses["rest"]})
    return spec.compile(), info, spec


def export_lab_xml(path: Path = LAB_XML, cfg: SceneConfig | None = None) -> Path:
    """Write the static lab scene MJCF (for the viewer)."""
    model, _, spec = build_model(cfg)
    xml = spec.to_xml()
    Path(path).write_text(xml)
    return Path(path)


def with_specimens(cfg: SceneConfig, specimens: list[SpecimenSpec]) -> SceneConfig:
    """Copy of ``cfg`` with a different specimen list."""
    return replace(cfg, specimens=specimens)
