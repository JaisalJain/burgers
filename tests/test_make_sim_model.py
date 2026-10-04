"""M1 gate: tools/make_sim_model.py is idempotent and applies the collision/mass model."""
import mujoco
import numpy as np

from burgers.paths import EXPORT_MJCF, ROBOT_XML, SIM_DIR


def test_regeneration_is_byte_identical(make_sim_model) -> None:
    tmp = SIM_DIR / "_test_burgers.xml"
    try:
        make_sim_model.main(tmp)
        assert tmp.read_bytes() == ROBOT_XML.read_bytes(), "sim/burgers.xml is stale or generation is not deterministic"
        first = tmp.read_bytes()
        make_sim_model.main(tmp)
        assert tmp.read_bytes() == first
    finally:
        tmp.unlink(missing_ok=True)


def test_collision_geoms_and_mass_allowance(make_sim_model) -> None:
    m = mujoco.MjModel.from_xml_path(str(ROBOT_XML))
    src = mujoco.MjModel.from_xml_path(str(EXPORT_MJCF))
    for link in ("base_link", "link1", "link2", "link3", "link4", "link5", "link6"):
        hulls = [m.geom(i).name for i in range(m.ngeom) if m.geom(i).name.startswith(f"{link}_col")]
        assert 1 <= len(hulls) <= 16, link
    for f in ("finger_l", "finger_r"):
        pad = m.geom(f"{f}_pad")
        assert pad.type == mujoco.mjtGeom.mjGEOM_BOX and pad.condim == 4 and pad.friction[0] == 1.0
    moving = ["link1", "link2", "link3", "link4", "link5", "link6", "finger_l", "finger_r"]
    added = sum(m.body(b).mass[0] - src.body(b).mass[0] for b in moving)
    assert abs(added - make_sim_model.EXTRA_MASS_G * 1e-3) < 1e-4
    ratio = [m.body(b).mass[0] / src.body(b).mass[0] for b in moving]
    assert np.ptp(ratio) < 1e-4                      # proportional distribution
    assert m.camera("wrist_cam").fovy[0] == 53.4
