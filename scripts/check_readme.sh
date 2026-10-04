#!/usr/bin/env bash
# Verify that the README commands work from a fresh clone in a fresh virtual environment.
#
#   scripts/check_readme.sh [SOURCE]
#
# SOURCE is what gets cloned: a local repo path (default: this repo, committed HEAD only) or a URL.
# Headless commands run for real (long ones in a reduced form that uses the same flags); viewer
# commands run with --smoke (build everything, exit before opening a window). Exits non-zero on
# the first failure. Any README change must pass this script.
set -euo pipefail

SRC="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
WORK="$(mktemp -d "${TMPDIR:-/tmp}/burgers_readme.XXXXXX")"
trap 'rm -rf "$WORK"' EXIT
step() { echo; echo "==> $*"; }
run() { echo "\$ $*"; local t0=$SECONDS; "$@"; echo "    ok ($((SECONDS - t0)) s)"; }

step "Install (README: Install)"
run git clone -q "$SRC" "$WORK/burgers"
cd "$WORK/burgers"
run python3 -m venv .venv
# shellcheck disable=SC1091
source .venv/bin/activate
run pip install -q -e ".[dev]"
run python -m pytest -q

step "Run the robot (viewer commands: --smoke, headless variants for real)"
run python scripts/demo.py --smoke
run python scripts/view_scene.py --smoke
run python scripts/move_to.py --pose home --smoke
run python scripts/move_to.py --pose home --headless
run python scripts/move_to.py --xyz 0.2 0.1 0.12 --headless
run python scripts/move_to.py --pose zero --headless

step "Evaluate (README: --episodes 50 --workers 8; reduced to 2 episodes / 2 workers here)"
run python scripts/run_sort.py
run python scripts/run_sort.py --episodes 2 --workers 2
test -s outputs/sort_summary.json

step "Generate demonstration data (README: --episodes 3; reduced to 1 episode here)"
run python scripts/run_sort.py --episodes 1 --video --record --img 160 120
test -s outputs/sort_ep0000.mp4
test -s outputs/demos/episode_0000.npz

step "After a CAD re-export"
run python tools/make_sim_model.py
run python scripts/build_scene.py
run git diff --exit-code -- sim/      # regeneration must reproduce the committed files
run python -m pytest -q

step "Run from outside the repo root"
cd /
run python "$WORK/burgers/scripts/run_sort.py" --episodes 1 --out "$WORK/out_elsewhere"

echo
echo "README check passed"
