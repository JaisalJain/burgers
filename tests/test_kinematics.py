"""M2 gate (part): closed-form FK/IK vs MuJoCo FK of the tcp body; IK round trip on every branch."""
import mujoco
import numpy as np
import pytest

from burgers.control.kinematics import IKError, Kinematics, rot_angle, topdown_rot
from burgers.paths import ROBOT_XML


@pytest.fixture(scope="module")
def kin() -> Kinematics:
    return Kinematics.default()


def test_fk_matches_mujoco_and_ik_round_trip(kin: Kinematics) -> None:
    m = mujoco.MjModel.from_xml_path(str(ROBOT_XML))
    d = mujoco.MjData(m)
    rng = np.random.default_rng(0)
    for _ in range(2000):
        q = rng.uniform(kin.p.lower, kin.p.upper)
        d.qpos[:6] = q
        mujoco.mj_kinematics(m, d)
        P, R = kin.fk(q)
        assert np.linalg.norm(P - d.body("tcp").xpos) < 1e-4                      # 0.1 mm
        assert np.degrees(rot_angle(R, d.body("tcp").xmat.reshape(3, 3))) < 0.05
        sols = kin.ik_all(P, R, q)
        assert any(np.allclose(s, q, atol=1e-6) for s in sols)
        for s in sols:
            P2, R2 = kin.fk(s)
            assert np.linalg.norm(P2 - P) < 1e-9 and rot_angle(R2, R) < 1e-6


def test_singularity_unreachable_and_dls(kin: Kinematics) -> None:
    q = np.array([0.3, 0.2, 0.9, 0.0, 0.0, 0.4])             # q5 = 0: wrist singular
    P, R = kin.fk(q)
    s = kin.ik(P, R, q_ref=np.array([0, 0, 0, 0.5, 0, 0]))
    assert np.linalg.norm(kin.fk(s)[0] - P) < 1e-9 and s[3] == pytest.approx(0.5)
    with pytest.raises(IKError):
        kin.ik(np.array([0.6, 0.0, 0.1]), topdown_rot(0.0))
    q0 = kin.p.poses["home"]
    target = kin.fk(q0 + 0.1)
    qd, res = kin.ik_dls(*target, q0)
    assert res < 1e-5
