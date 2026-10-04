"""The 'Drive it from Python' snippet in README.md, verbatim, must keep working."""
import re

import numpy as np

from burgers.paths import ROOT

SNIPPET = '''
import numpy as np
from burgers.control.trajectory import plan_joint
from burgers.robot import BurgersSim

sim = BurgersSim()                    # lab scene: arm, tray, fixture, bins, specimens
sim.reset("home")                     # start at the home keyframe
target = np.array([0.20, 0.10, 0.12]) # TCP target [m]; bench top is z = 0
q, _ = sim.kin.topdown_ik(target, yaw=0.0)            # gripper pointing straight down
sim.execute(plan_joint(sim.q, q), settle=0.3)         # time-optimal move on the servo model
sim.gripper_close()                   # force-limited (20 N)
sim.settle(0.5)
pos, R = sim.tcp_pose()
print("TCP [mm]:", np.round(pos * 1000, 1), " gripper [mm]:", round(sim.gripper_width * 1000, 1))
'''


def test_snippet_is_in_readme() -> None:
    readme = (ROOT / "README.md").read_text()
    blocks = re.findall(r"```python\n(.*?)```", readme, flags=re.S)
    assert any(b.strip() == SNIPPET.strip() for b in blocks), "README snippet and test differ"


def test_snippet_runs() -> None:
    ns: dict = {}
    exec(SNIPPET, ns)
    sim, target = ns["sim"], ns["target"]
    pos, _ = sim.tcp_pose()
    assert np.linalg.norm(pos - target) < 1e-3          # within 1 mm
    assert sim.gripper_width < 0.002                     # closed
