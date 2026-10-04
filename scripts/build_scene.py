"""Export the static lab-bench scene to sim/lab.xml (rebuilds textures as needed).

Usage:  python scripts/build_scene.py [--out sim/lab.xml]
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from burgers import runtime  # noqa: E402

runtime.headless()

import argparse  # noqa: E402

from burgers.paths import LAB_XML  # noqa: E402
from burgers.scene import export_lab_xml  # noqa: E402

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=LAB_XML)
    print("wrote", export_lab_xml(ap.parse_args().out))
