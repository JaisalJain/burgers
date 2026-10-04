"""M0 smoke test: the bare-arm scene loads and both keyframes hold pose without contacts."""
import mujoco
import numpy as np
import pytest

from burgers.params import load_params
from burgers.paths import SCENE_XML


@pytest.mark.parametrize("key", ["home", "rest"])
def test_scene_keyframe_holds(key: str) -> None:
    m = mujoco.MjModel.from_xml_path(str(SCENE_XML))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    q0 = d.qpos[:6].copy()
    for _ in range(int(1.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    assert np.degrees(np.abs(d.qpos[:6] - q0)).max() < 0.01
    assert d.ncon == 0


def test_params_match_keyframes() -> None:
    p = load_params()
    m = mujoco.MjModel.from_xml_path(str(SCENE_XML))
    for key in ("home", "rest"):
        assert np.allclose(m.key(key).qpos[:6], p.poses[key], atol=1e-6)
    assert p.d1 == pytest.approx(0.110) and p.d6 == pytest.approx(0.100)
    assert p.stall[1] == pytest.approx(8.82)
