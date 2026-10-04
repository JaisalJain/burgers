"""Validate the sim self-collision model against arm6/description/selfcollision_map.json.

Usage:  python scripts/validate_collision.py [--model sim/burgers.xml]
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from burgers import runtime  # noqa: E402

runtime.headless()

import argparse  # noqa: E402

from burgers.collision_check import named_pose_contacts, validate  # noqa: E402
from burgers.paths import ROBOT_XML  # noqa: E402

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--model", default=str(ROBOT_XML))
    args = ap.parse_args()
    rep = validate(args.model)
    print(rep.table())
    print("missed (FN) GT pairs:", dict(rep.fn_pairs.most_common()))
    print("false-alarm (FP) sim pairs:", dict(rep.fp_pairs.most_common()), "poses", rep.false_alarms)
    print("named poses robot contacts:", named_pose_contacts(args.model))
