#!/usr/bin/env bash
# Verify that the README commands work from a fresh clone in a fresh virtual environment.
#
#   tools/check_readme.sh [SOURCE]
#
# SOURCE is what gets cloned: a local repo path (default: this repo, committed HEAD only) or a URL.
# Headless commands run for real (long ones in a reduced form that uses the same options); the
# viewer commands run with --smoke (build everything, exit before opening a window) and the sim
# console runs the README session with --headless. Exits non-zero on the first failure.
# Any README change must pass this script (clean `env -i` shell and ROS-sourced shell).
set -euo pipefail

SRC="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
WORK="$(mktemp -d "${TMPDIR:-/tmp}/burgers_readme.XXXXXX")"
trap 'rm -rf "$WORK"' EXIT
step() { echo; echo "==> $*"; }
run() { echo "\$ $*"; local t0=$SECONDS; "$@"; echo "    ok ($((SECONDS - t0)) s)"; }

step "Quick start"
run git clone -q "$SRC" "$WORK/burgers"
cd "$WORK/burgers"
run python3 -m venv .venv
# shellcheck disable=SC1091
source .venv/bin/activate
run pip install -q -e ".[dev]"
run python -m pytest -q
run burgers --help

step "Interactive simulator (viewer: --smoke; the README session: --headless)"
run burgers sim --smoke
run burgers sim --headless --exit -c "rest; home; move 0.2 0.1 0.12; open; line 0.2 0.1 0.08; close; sort 2; status"
run burgers sim --headless --exit -c "shuffle 3; jog j1 20; joints 0 15 80 0 85 0; grip 30; reset"

step "Watch the task (--smoke)"
run burgers demo --smoke

step "Evaluation (README: --episodes 50 --workers 8; reduced here)"
run burgers eval
run burgers eval --episodes 2 --workers 2 --video 1
test -s outputs/sort_summary.json
test -s outputs/sort_ep0000.mp4
run burgers eval --episodes 1 --obs-noise-mm 2

step "Recording demonstrations (reduced to 1 small episode)"
run burgers record --episodes 1 --img 160 120
test -s outputs/demos/episode_0000.npz

step "Command reference / development"
run burgers build --check
run burgers build
run git diff --exit-code -- sim/      # regeneration must reproduce the committed files
run burgers validate
run burgers render --out "$WORK/stills"
run python -m burgers --version
run ruff check .

step "Run from outside the repo root"
cd /
run burgers eval --out "$WORK/out_elsewhere"

echo
echo "README check passed"
