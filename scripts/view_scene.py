"""Open the lab scene in the interactive MuJoCo viewer to explore it and jog the joints by hand.

The arm starts at the home pose. In the right panel, open **Control** and drag the sliders:
a_j1 ... a_j6 are the joint position targets [rad], a_grip the opening per finger [m].
Left panel: Simulation -> Key (0 = home, 1 = rest) -> Load key to jump to a named pose.

Usage:  python scripts/view_scene.py [--key home|rest] [--rebuild] [--smoke]
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from burgers import runtime  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--key", default="home", choices=["home", "rest"])
    ap.add_argument("--rebuild", action="store_true", help="regenerate sim/lab.xml first")
    ap.add_argument("--smoke", action="store_true", help="load everything, then exit without opening a window")
    args = ap.parse_args()
    runtime.interactive(require_display=not args.smoke)

    import mujoco
    import mujoco.viewer

    from burgers.paths import LAB_XML
    from burgers.scene import export_lab_xml

    if args.rebuild or not LAB_XML.exists():
        export_lab_xml()
    m = mujoco.MjModel.from_xml_path(str(LAB_XML))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key(args.key).id)
    if args.smoke:
        print(f"view_scene smoke OK: {LAB_XML.name} loaded ({m.nbody} bodies, {m.ngeom} geoms, {m.nu} actuators)")
        return
    print(__doc__.split("\n\n")[1])
    mujoco.viewer.launch(m, d)


if __name__ == "__main__":
    main()
