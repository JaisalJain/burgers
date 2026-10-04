"""Launch the interactive MuJoCo viewer on the lab scene (builds sim/lab.xml if missing).

Usage:  python scripts/view_scene.py [--rebuild] [--key home]
"""
import argparse

import mujoco
import mujoco.viewer

from burgers.paths import LAB_XML
from burgers.scene import export_lab_xml

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--rebuild", action="store_true")
    ap.add_argument("--key", default="home")
    args = ap.parse_args()
    if args.rebuild or not LAB_XML.exists():
        export_lab_xml()
    m = mujoco.MjModel.from_xml_path(str(LAB_XML))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key(args.key).id)
    mujoco.viewer.launch(m, d)
