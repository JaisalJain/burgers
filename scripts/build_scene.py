"""Export the static lab-bench scene to sim/lab.xml (rebuilds textures as needed).

Usage:  python scripts/build_scene.py [--out sim/lab.xml]
"""
import argparse
from pathlib import Path

from burgers.paths import LAB_XML
from burgers.scene import export_lab_xml

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=LAB_XML)
    print("wrote", export_lab_xml(ap.parse_args().out))
