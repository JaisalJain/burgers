# Phase 3 progress (MuJoCo sim on Ubuntu)

_Started 2026-10-04. This is the resume point: what was built, gate numbers, decisions and open issues, per milestone._

## 3.0 Servo model (done before the Phase 3 run)
**Cause.** The export had placeholder gains: kp 20, damping 0.05, no kv, armature 0.01. The joints were badly underdamped:
- 40–90 % overshoot and about 22 oscillations
- peak speeds of 13–17 rad/s, against servo limits of 4–8 rad/s

**Fix.** `tools/make_sim_model.py` now builds `sim/burgers.xml` from the untouched export:

| Setting | Value |
|---|---|
| kp | stall torque at 5° error: J1/J4–J6 33.7, J2 101, J3 56 N·m/rad |
| joint damping | stall / no-load speed (back-EMF line): J1/J4–J6 0.62, J2 2.24, J3 0.62 |
| actuator kv | ζ 0.9 at worst-case inertia |
| armature | 0.02 (J2 0.08), estimate |
| frictionloss | 0.02–0.10, estimate |
| gravity | `gravcomp=1` plus `actuatorgravcomp`, emulating the servo's integral action; it counts against the torque limit |
| gripper | ±20 N force limit, kp 2000, kv 40 |
| solver | timestep 0.002, implicitfast |

**Result:**
- Overshoot ≤ 0.1 %; 2 % settling in 0.19–0.38 s.
- Peak speeds stay under no-load (J2 3.7 vs 3.94; J3 6.3 vs 7.87; J1/J5 4.5 vs 4.72 rad/s).
- home and rest hold with 0 drift and 0 contacts.

**Still to identify on hardware:** armature, frictionloss, and the real servo P gain.

---

## M0: repo and tooling ✅
**Built:**
- `.gitignore`
- the `burgers/` package (`paths`, `params` loading `docs/design_params.yaml`), `pyproject.toml` (`pip install -e .[dev]`)
- `CLAUDE.md`
- `.claude/settings.json` with attribution disabled (`attribution.commit/pr = ""` plus the legacy `includeCoAuthoredBy: false`)
- `tests/test_smoke.py`
- the GitHub repo `JaisalJain/burgers`

**Decisions:**
- **History rewrite.** The initial commit had tracked `.venv/` (9,307 files, about 64 MB) and `MUJOCO_LOG.TXT`. With the user's approval, it was amended before the first push to drop them, and the pack fell from 64.5 MB to 8.3 MB. `MUJOCO_LOG.TXT` was deleted.
- **ROS pytest plugins.** ROS Jazzy is on `PYTHONPATH` and its pytest plugins fail to import, so `pyproject.toml` disables them with `-p no:...`.
- **Docs.** `docs/PROMPT_*.md` and the old `04-phase3-progress.md`, now folded in above, are gitignored.

**Gate:**

| Check | Result |
|---|---|
| `git status` clean after commit | ✅ |
| GitHub repo exists | ✅ |
| `pytest`: scene loads; home and rest hold (< 0.01°) with 0 contacts | ✅ 3 passed |
