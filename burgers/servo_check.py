"""Step-response check of the servo model: overshoot, settling and peak speed per joint."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from burgers.paths import ROBOT_XML

# joint -> (step size rad, no-load speed rad/s)
STEP_TESTS: dict[str, tuple[float, float]] = {
    "j2": (0.6, 3.94), "j3": (-0.8, 7.87), "j5": (-0.8, 4.72), "j1": (1.0, 4.72),
}


@dataclass
class StepResult:
    """Step-response metrics for one joint."""

    joint: str
    step_deg: float
    overshoot_pct: float
    settle_s: float
    crossings: int
    peak_speed: float
    noload_speed: float
    final_err_deg: float

    def __str__(self) -> str:
        return (f"{self.joint}: step {self.step_deg:+.0f} deg | overshoot {self.overshoot_pct:5.2f}% | "
                f"settle(2%) {self.settle_s:4.2f}s | crossings {self.crossings:3d} | peak speed "
                f"{self.peak_speed:4.2f} rad/s (no-load {self.noload_speed}) | final err {self.final_err_deg:+.3f} deg")


def step_response(model_path: Path | str = ROBOT_XML, duration: float = 3.0) -> list[StepResult]:
    """Command each test joint from home by a step and measure the response."""
    m = mujoco.MjModel.from_xml_path(str(model_path))
    d = mujoco.MjData(m)
    home = m.key("home").id
    results = []
    for jn, (delta, w0) in STEP_TESTS.items():
        mujoco.mj_resetDataKeyframe(m, d, home)
        mujoco.mj_forward(m, d)
        qa = m.jnt_qposadr[m.joint(jn).id]
        da = m.jnt_dofadr[m.joint(jn).id]
        tgt = d.qpos[qa] + delta
        d.ctrl[m.actuator("a_" + jn).id] = tgt
        traj, vmax = [], 0.0
        for _ in range(int(duration / m.opt.timestep)):
            mujoco.mj_step(m, d)
            traj.append(d.qpos[qa])
            vmax = max(vmax, abs(d.qvel[da]))
        traj = np.array(traj)
        over = max(0.0, np.max((traj - tgt) * np.sign(delta)) / abs(delta) * 100)
        band = np.abs(traj - tgt) > 0.02 * abs(delta)
        settle = (np.where(band)[0].max() + 1) * m.opt.timestep if band.any() else 0.0
        zc = int(np.sum(np.diff(np.sign(traj - tgt)) != 0))
        results.append(StepResult(jn, float(np.degrees(delta)), float(over), float(settle), zc,
                                  float(vmax), w0, float(np.degrees(traj[-1] - tgt))))
    return results
