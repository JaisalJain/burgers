"""M2: trajectory profiles respect the limits; Cartesian lines are straight and continuous."""
import numpy as np
import pytest

from burgers.control.kinematics import Kinematics, topdown_rot
from burgers.control.trajectory import TrajectoryError, plan_cartesian_line, plan_joint, plan_waypoints


@pytest.fixture(scope="module")
def kin() -> Kinematics:
    return Kinematics.default()


def test_joint_profile_within_limits_and_synchronised(kin: Kinematics) -> None:
    rng = np.random.default_rng(0)
    for _ in range(50):
        q0, q1 = rng.uniform(kin.p.lower, kin.p.upper, (2, 6))
        tr = plan_joint(q0, q1)
        v, a = tr.max_abs()
        assert np.all(v <= kin.p.vmax * (1 + 1e-6)) and np.all(a <= kin.p.amax * (1 + 1e-6))
        assert max(np.max(v / kin.p.vmax), np.max(a / kin.p.amax)) > 0.95       # near time-optimal
        assert np.allclose(tr.q[0], q0) and np.allclose(tr.q[-1], q1)
        assert np.allclose(tr.qd[[0, -1]], 0)
        # synchronised: every joint's normalised progress is identical
        prog = (tr.q - q0) / np.where(np.abs(q1 - q0) > 1e-9, q1 - q0, 1)
        moving = np.abs(q1 - q0) > 1e-6
        assert np.ptp(prog[:, moving], axis=1).max() < 1e-9


def test_waypoints_chain(kin: Kinematics) -> None:
    h = kin.p.poses["home"]
    tr = plan_waypoints([h, h + 0.3, h - 0.2, h], dwell=0.1)
    assert np.allclose(tr.q[-1], h) and np.all(np.diff(tr.t) > 0)


def test_cartesian_line_straight(kin: Kinematics) -> None:
    q0 = kin.topdown_ik(np.array([0.20, 0.06, 0.12]), 0.0)[0]
    p0, R0 = kin.fk(q0)
    p1 = np.array([0.24, -0.05, 0.05])
    tr = plan_cartesian_line(kin, q0, p1, topdown_rot(0.4))
    pts = np.array([kin.fk(q)[0] for q in tr.q[::5]])
    d = p1 - p0
    u = d / np.linalg.norm(d)
    off = (pts - p0) - np.outer((pts - p0) @ u, u)
    assert np.linalg.norm(off, axis=1).max() < 5e-4                      # <= 0.5 mm deviation
    assert np.linalg.norm(kin.fk(tr.q[-1])[0] - p1) < 1e-6
    v, a = tr.max_abs()
    assert np.all(v <= kin.p.vmax) and np.all(a <= kin.p.amax)


def test_cartesian_line_unreachable_raises(kin: Kinematics) -> None:
    q0 = kin.p.poses["home"]
    with pytest.raises(TrajectoryError):
        plan_cartesian_line(kin, q0, np.array([0.55, 0.0, 0.1]), topdown_rot(0.0))
