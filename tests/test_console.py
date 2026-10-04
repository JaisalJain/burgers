"""The persistent sim console (headless): commands drive one world without relaunching."""
import numpy as np
import pytest

from burgers.robot import BurgersSim
from burgers.ui.console import Console


@pytest.fixture(scope="module")
def con():
    lines: list[str] = []
    c = Console(BurgersSim(), out=lines.append)
    c.lines = lines
    return c


def run(c: Console, line: str) -> str:
    c.lines.clear()
    errors = c.errors
    assert c.execute(line)
    out = "\n".join(c.lines)
    c.new_errors = c.errors - errors
    return out


def test_named_poses_and_move(con: Console) -> None:
    run(con, "rest; home")
    assert con.new_errors == 0
    assert np.allclose(con.sim.q, con.sim.kin.p.poses["home"], atol=np.radians(0.1))
    out = run(con, "move 0.2 0.1 0.12")
    assert "error 0.0" in out and con.new_errors == 0
    assert np.linalg.norm(con.sim.tcp_pose()[0] - [0.2, 0.1, 0.12]) < 5e-4
    run(con, "line 0.2 0.0 0.10")
    assert np.linalg.norm(con.sim.tcp_pose()[0] - [0.2, 0.0, 0.10]) < 5e-4


def test_joints_jog_and_gripper(con: Console) -> None:
    run(con, "joints 10 15 80 0 85 0; jog j1 -10; open")
    assert con.new_errors == 0
    assert np.degrees(con.sim.q[0]) == pytest.approx(0.0, abs=0.2)
    assert con.sim.gripper_width > 0.058
    run(con, "grip 20")
    assert con.sim.gripper_width == pytest.approx(0.020, abs=1e-3)


def test_errors_do_not_break_the_session(con: Console) -> None:
    for bad in ("move 0.6 0 0.1", "joints 0 0 200 0 0 0", "jog j9 10", "move 200 0 100", "frobnicate"):
        run(con, bad)
        assert con.new_errors == 1, bad
    run(con, "home")
    assert con.new_errors == 0


def test_sort_and_shuffle(con: Console) -> None:
    run(con, "reset")
    out = run(con, "sort 2")
    assert "sorted 2/2 correctly, 0 unintended collisions; 6 left" in out
    out = run(con, "shuffle 3; status")
    assert "new tray (seed 3)" in out and con.new_errors == 0
    assert not con.execute("quit")
