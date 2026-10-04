"""M1 gate: lab scene loads, keyframes are robot-contact-free, cameras render, targets reachable."""
import mujoco
import numpy as np
import pytest

from burgers.control.kinematics import Kinematics
from burgers.model.collision import robot_body_ids
from burgers.paths import LAB_XML, SIM_DIR
from burgers.world.scene import SPECIMEN_DIMS, build_model, build_spec, export_lab_xml


@pytest.fixture(scope="module")
def lab():
    m = mujoco.MjModel.from_xml_path(str(LAB_XML))
    return m, mujoco.MjData(m)


def test_lab_xml_up_to_date() -> None:
    tmp = SIM_DIR / "_test_lab.xml"
    try:
        export_lab_xml(tmp)
        assert tmp.read_text() == LAB_XML.read_text(), "sim/lab.xml is stale: run scripts/build_scene.py"
    finally:
        tmp.unlink(missing_ok=True)


@pytest.mark.parametrize("key", ["home", "rest"])
def test_keyframes_robot_contact_free(lab, key: str) -> None:
    m, d = lab
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    robot = robot_body_ids(m)
    q0 = d.qpos[:6].copy()
    for _ in range(500):
        mujoco.mj_step(m, d)
        for c in d.contact[: d.ncon]:
            assert m.geom_bodyid[c.geom1] not in robot and m.geom_bodyid[c.geom2] not in robot
    assert np.degrees(np.abs(d.qpos[:6] - q0)).max() < 0.05


def test_specimens_settle_on_seats(lab) -> None:
    m, d = lab
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    for _ in range(500):
        mujoco.mj_step(m, d)
    _, info = build_spec()
    for sid, pname in info.default_assignment.items():
        seat = info.pocket(pname).seat
        z_expect = seat[2] + SPECIMEN_DIMS[info.specimen(sid).kind]["height"] / 2
        assert abs(d.body(f"spec_{sid}").xpos[2] - z_expect) < 1e-3, sid


def test_cameras_render(lab) -> None:
    m, d = lab
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, 480, 640)
    try:
        for cam in ("front_cam", "top_cam", "wrist_cam"):
            r.update_scene(d, camera=cam)
            img = r.render()
            assert img.shape == (480, 640, 3) and img.std() > 10, cam
    finally:
        r.close()


def test_all_targets_reachable_top_down() -> None:
    _, info = build_spec()
    k = Kinematics.default()
    lo, hi = k.p.topdown_band
    targets = info.reach_targets()
    assert len(targets) > 100
    for name, pos, yaw in targets:
        assert lo <= np.hypot(pos[0], pos[1]) <= hi, name
        q, _ = k.topdown_ik(pos, yaw)
        assert k.p.within_limits(q), name


def test_wrist_cam_sees_fingertips() -> None:
    """Fingertips (closed, home) project inside the 640x480 wrist image, at its edge."""
    m, _, _ = build_model()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    cid = m.camera("wrist_cam").id
    R, p = d.cam_xmat[cid].reshape(3, 3), d.cam_xpos[cid]
    f = 240 / np.tan(np.radians(m.cam_fovy[cid] / 2))
    tip = d.body("tcp").xpos + d.body("link6").xmat.reshape(3, 3) @ np.array([0.010, 0.0, 0.0209])
    v = R.T @ (tip - p)
    u = 320 + f * v[0] / -v[2]
    assert 0 <= u <= 40 or 600 <= u <= 640
