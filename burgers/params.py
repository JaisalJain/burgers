"""Design parameters loaded from ``docs/design_params.yaml`` (the source of truth).

All values are converted to SI units (m, rad, kg, N*m, s).
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

from burgers.paths import DESIGN_PARAMS

JOINTS: tuple[str, ...] = ("j1", "j2", "j3", "j4", "j5", "j6")


@dataclass(frozen=True)
class ArmParams:
    """Kinematic, limit and actuator parameters of the arm (SI units)."""

    h_j1: float
    d1: float
    a2: float
    a3: float
    l_34: float
    l_56: float
    d6: float
    lower: np.ndarray            # (6,) rad
    upper: np.ndarray            # (6,) rad
    vmax: np.ndarray             # (6,) rad/s trajectory limit
    amax: np.ndarray             # (6,) rad/s^2 trajectory limit
    stall: np.ndarray            # (6,) N*m at the joint
    rated: np.ndarray            # (6,) N*m at the joint
    noload_speed: np.ndarray     # (6,) rad/s at the joint
    finger_max: float            # m travel per finger
    poses: dict[str, np.ndarray] = field(default_factory=dict)   # rad
    wrist_cam_pos: np.ndarray = field(default_factory=lambda: np.zeros(3))
    wrist_cam_fov_diag_deg: float = 80.0
    topdown_band: tuple[float, float] = (0.120, 0.3075)

    def within_limits(self, q: np.ndarray, tol: float = 1e-9) -> bool:
        """True if every joint of ``q`` lies inside the as-built limits."""
        q = np.asarray(q)[:6]
        return bool(np.all(q >= self.lower - tol) and np.all(q <= self.upper + tol))


def _torque(entry: list[str]) -> tuple[float, float]:
    vals = {}
    for s in entry:
        k, v = str(s).split()
        vals[k] = float(v)
    return vals["rated"], vals["stall"]


@lru_cache(maxsize=4)
def load_params(path: Path | str = DESIGN_PARAMS) -> ArmParams:
    """Parse the design-parameter yaml into an :class:`ArmParams`."""
    y = yaml.safe_load(Path(path).read_text())
    k = y["kinematics"]
    mm = 1e-3
    lower = np.radians([float(y["joints"][j][1]) for j in JOINTS])
    upper = np.radians([float(y["joints"][j][2]) for j in JOINTS])
    tq = y["actuators"]["joint_torque_Nm"]
    rs = [_torque(tq[j]) if j in tq else _torque(tq["j4_j6"]) for j in JOINTS]
    # no-load speeds quoted in the motion_limits comment: J1/J4-J6 4.72, J2 3.94, J3 7.87 rad/s
    noload = np.array([4.72, 3.94, 7.87, 4.72, 4.72, 4.72])
    grip = str(y["joints"]["gripper"][2])
    finger_max = float(re.findall(r"[\d.]+", grip)[0]) * mm
    cam = y["cameras"]["wrist"]
    band = y["payload"]["topdown_pick_band_mm"]
    return ArmParams(
        h_j1=k["h_j1"] * mm, d1=k["d1"] * mm, a2=k["a2"] * mm, a3=k["a3"] * mm,
        l_34=k["l_34"] * mm, l_56=k["l_56"] * mm, d6=k["d6"] * mm,
        lower=lower, upper=upper,
        vmax=np.array(y["motion_limits"]["vmax_rad_s"], dtype=float),
        amax=np.array(y["motion_limits"]["amax_rad_s2"], dtype=float),
        rated=np.array([r for r, _ in rs]), stall=np.array([s for _, s in rs]),
        noload_speed=noload, finger_max=finger_max,
        poses={n: np.radians(v) for n, v in y["named_poses"].items()},
        wrist_cam_pos=np.array(cam["xyz_link_m"], dtype=float),
        wrist_cam_fov_diag_deg=float(cam["fov_diag_deg"]),
        topdown_band=(band[0] * mm, band[1] * mm),
    )
