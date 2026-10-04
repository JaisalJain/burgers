"""M2 gate: tracking <= 1 deg RMS and torque <= 90 % stall on a 10-waypoint path at full limits;
the collision-aware path check rejects colliding paths."""
import numpy as np
import pytest

from burgers.control.trajectory import plan_joint, plan_waypoints
from burgers.robot import BurgersSim


@pytest.fixture(scope="module")
def sim() -> BurgersSim:
    s = BurgersSim()
    s.reset("home")
    return s


def ten_waypoints(sim: BurgersSim, seed: int = 11) -> list[np.ndarray]:
    """Home plus 9 random in-limit, collision-free waypoints with large shoulder moves."""
    k, p = sim.kin, sim.kin.p
    rng = np.random.default_rng(seed)
    wps = [p.poses["home"]]
    lo, hi = p.lower + np.radians(10), p.upper - np.radians(10)
    while len(wps) < 10:
        q = rng.uniform(lo, hi)
        q[1] = rng.uniform(-1.0, 1.0)
        P, R = k.fk(q)
        if P[2] < 0.12 or k.wrist_centre(P, R)[2] < 0.18 or np.hypot(*P[:2]) > 0.35:
            continue
        if abs(q[1] - wps[-1][1]) < 0.8 or sim.check_path(plan_joint(wps[-1], q)):
            continue
        wps.append(q)
    return wps


def test_ten_waypoint_tracking_and_torque(sim: BurgersSim) -> None:
    sim.reset("home")
    tr = plan_waypoints(ten_waypoints(sim))
    v, _ = tr.max_abs()
    assert np.all(v / sim.kin.p.vmax > 0.8)                      # every joint near its vmax
    assert not sim.check_path(tr)
    rep = sim.execute(tr, settle=0.3)
    print("\nRMS deg", rep.rms_err_deg.round(3), "max deg", rep.max_err_deg.round(2),
          "torque/stall", rep.max_torque_frac.round(2))
    assert np.all(rep.rms_err_deg <= 1.0)
    assert np.all(rep.max_torque_frac <= 0.9)
    assert not rep.unexpected_contacts


def test_path_check_rejects_self_collision(sim: BurgersSim) -> None:
    sim.reset("home")
    bad = np.radians([0, 50, 135, 0, 110, 0])              # CAD map: colliding (j3 135, j5 110)
    hits = sim.check_path(plan_joint(sim.q, bad))
    assert any(c.kind == "robot-robot" for c in hits)


def test_path_check_rejects_scene_collision(sim: BurgersSim) -> None:
    sim.reset("home")
    q, _ = sim.kin.topdown_ik(np.array([0.175, 0.055, 0.010]), 0.0)   # TCP into a tray pocket rim
    hits = sim.check_path(plan_joint(sim.q, q))
    assert any(c.kind in ("robot-scene", "robot-specimen") for c in hits)
