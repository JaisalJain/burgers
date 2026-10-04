"""Step-response test of the servo model (see burgers.servo_check).

Usage:  python tools/step_test.py [sim/burgers.xml]
"""
import sys

from burgers.paths import ROBOT_XML
from burgers.servo_check import step_response

if __name__ == "__main__":
    for r in step_response(sys.argv[1] if len(sys.argv) > 1 else ROBOT_XML):
        print(r)
